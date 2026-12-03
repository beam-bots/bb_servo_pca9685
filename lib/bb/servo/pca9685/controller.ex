# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Servo.PCA9685.Controller do
  @moduledoc """
  A controller that manages a PCA9685 PWM device.

  This controller wraps a `PCA9685.Device` process and provides an interface
  for actuators to set servo pulse widths. Multiple actuators can share a
  single controller, with each actuator controlling a different channel (0-15).

  ## Configuration

  The controller is typically defined in the robot DSL:

      controllers do
        controller :pca9685, {BB.Servo.PCA9685.Controller,
          bus: "i2c-1",
          address: 0x40,
          pwm_freq: 50
        }
      end

  ## Options

  - `:bus` - (required) The I2C bus name, e.g., `"i2c-1"`
  - `:address` - (required) The I2C address of the PCA9685, e.g., `0x40`
  - `:pwm_freq` - PWM frequency in Hz (default: 50, suitable for servos)
  - `:oe_pin` - Optional GPIO pin for output enable control

  ## The OE pin is the arm gate

  With an `:oe_pin` configured, outputs are enabled (OE low) only while the
  robot is armed. The controller opens the device with outputs disabled unless
  the robot is armed at that moment, enables them when the robot is armed, and
  disables them when it leaves `:armed` - to `:disarming`, `:disarmed` or
  `:error`. It follows the safety controller's transitions on the
  `[:state_machine]` topic, and `BB.Safety.armed?/1` when it opens the device.
  `:output_enable` is refused unless the robot is armed.

  So servos on a board with an OE pin are limp until the robot is armed, even
  though their actuators send an initial position at start-up: the pulse
  trains run, but the outputs stay disabled. Without an `:oe_pin`, outputs are
  live as soon as the device opens and nothing here changes.

  If a parameter change moves the controller off a board it couldn't turn off,
  and that board shares the OE pin, enabling the pin would bring the old board
  back too. The controller keeps outputs disabled, reports a
  `BB.Error.Hardware.PreviousBoardUnsafe` through `BB.Safety.report_error/3`,
  and tries the old board again each time the robot is armed.

  ## Safety

  The controller registers with `BB.Safety`. Its `disarm/1` sets the chip's
  ALL_LED full-OFF bit, which stops the pulse train on every channel, and drives
  the OE pin high if one is configured. Each `BB.Servo.PCA9685.Actuator` also
  turns its own channel off.

  `disarm/1` does not depend on this process. While the controller is alive it
  does the work itself, through its `PCA9685.Device`. If it has crashed,
  doesn't answer within a second, or the robot has stopped, `disarm/1` opens
  the I2C bus from the options it registered and writes to the chip directly.
  It returns `:ok` only when the chip acknowledged the write and, if an OE pin
  is configured, the pin was driven high. Otherwise the robot goes to `:error`.

  Limits:

  - If the bus can't be opened or the chip doesn't acknowledge, the disarm fails
    and the robot goes to `:error`. A board that has lost power is already off,
    because full-OFF is its power-on state, but the software can't tell that
    apart from a broken bus.
  - Most RC servos go limp when their pulse train stops. Some digital servos
    hold their last position instead, and for those only cutting servo power
    makes them safe.
  - When `disarm/1` drives the OE pin directly, the pin is released when the
    callback returns. What a released GPIO line does is up to the GPIO driver,
    and some breakout boards pull OE low (outputs enabled). Fit a pull-up if
    OE has to stay high with nothing driving it. The full-OFF bit stays set
    either way.
  - While the controller is alive but stuck, its device still holds the OE
    pin, so the direct request fails and the robot goes to `:error`, even when
    the I2C write succeeded.

  When a parameter change moves the controller to another bus, address or OE
  pin, `handle_options/2` makes the hardware it is leaving safe before
  switching. That is best effort, and a failure is logged rather than blocking
  the switch, unless the old board shares the OE pin (see above). Disarm covers
  the hardware the controller is driving now.

  ### Without an OE pin

  Every safe state is then reached over I2C: disarming, turning off a board
  the controller is leaving, and resetting the chip when it is opened. Safety
  depends on the bus working. If the bus is faulty - a broken wire, or a bus
  stuck low - while the board still has power, nothing in software can stop
  the outputs. The robot goes to `:error`, but the servos keep their last
  pulses.

  A bus or address change also goes ahead when the old board can't be reached.
  It is logged as a warning, and the old board may keep driving its last
  outputs.

  For anything that could hurt itself or someone nearby, wire the OE pin, which
  works without the bus, and fit a way to cut servo power. Without OE, cutting
  power is the only protection against a bus fault.
  """
  use BB.Controller,
    options_schema: [
      bus: [
        type: :string,
        doc: "The I2C bus name (e.g., \"i2c-1\")",
        required: true
      ],
      address: [
        type: :integer,
        doc: "The I2C address of the PCA9685 (e.g., 0x40)",
        required: true
      ],
      pwm_freq: [
        type: :pos_integer,
        doc: "PWM frequency in Hz",
        default: 50
      ],
      oe_pin: [
        type: :pos_integer,
        doc: "GPIO pin for output enable control",
        required: false
      ]
    ]

  alias BB.Error.Hardware.BusError
  alias BB.Error.Hardware.NoOutputEnablePin
  alias BB.Error.Hardware.OutputDisableFailed
  alias BB.Error.Hardware.PreviousBoardUnsafe
  alias BB.Error.State.NotArmed
  alias BB.Message
  alias BB.Process, as: BBProcess
  alias BB.Servo.PCA9685.Outputs
  alias BB.StateMachine.Transition

  require Logger

  @live_call_timeout 1_000
  @safety_states [:armed, :disarmed, :disarming, :error]

  @doc """
  Turn every output on the PCA9685 fully off, and drive the OE pin high if one
  is configured.

  Called by `BB.Safety.Controller` when the robot is disarmed or crashes, with
  the opts registered in `init/1`: the robot, the controller's name, the bus,
  the address and the OE pin.

  A live controller does the work itself, through its `PCA9685.Device`, which
  is open at its current bus and address and holds the OE pin. If it is dead,
  doesn't answer within #{@live_call_timeout}ms, or fails, the outputs are
  turned off over a fresh I2C connection opened from the registered opts, and
  the OE pin is requested directly and driven high.

  Returns `:ok` only when the chip acknowledged the write and, if an OE pin is
  configured, the pin was driven high. Otherwise returns the first failure as
  a `BB.Error.Hardware.BusError` or `BB.Error.Hardware.OutputDisableFailed`,
  and the robot goes to `:error`. Both are always attempted.
  """
  @impl BB.Controller
  def disarm(opts) do
    case call_live(Keyword.fetch!(opts, :robot), Keyword.fetch!(opts, :name), :disarm) do
      :ok ->
        :ok

      _unreachable_or_failed ->
        first_error([
          Outputs.turn_off_all(Keyword.fetch!(opts, :bus), Keyword.fetch!(opts, :address)),
          disable_directly(opts[:oe_pin], opts[:name])
        ])
    end
  end

  @impl BB.Controller
  def init(opts) do
    bb = Keyword.fetch!(opts, :bb)
    device_opts = device_opts(opts)

    # Subscribed before `armed?/1` is read, so no transition can fall between
    # the two.
    {:ok, _subscription} =
      BB.PubSub.subscribe(bb.robot, [:state_machine], message_types: [Transition])

    state = %{
      bb: bb,
      device: nil,
      device_opts: device_opts,
      oe_pin: opts[:oe_pin],
      name: List.last(bb.path),
      armed?: BB.Safety.armed?(bb.robot),
      unsafe_boards: []
    }

    open_device(state)
  end

  @doc """
  Reopen the PCA9685 when a parameter changes the bus, address, PWM frequency or
  OE pin.

  When the bus, address or OE pin changes, the hardware being left is made safe
  first: the old board's ALL_LED full-OFF bit is set and the old OE pin, if
  there was one, is driven high. The old board may never have been reachable
  (a wrong address is a common reason to change it), so this is best effort: a
  failure is logged as a warning naming the old bus and address, and the switch
  goes ahead. A change to the PWM frequency alone doesn't touch the old outputs,
  because the board stays the same.

  Opening the device initialises the chip, so every channel stops pulsing until
  its actuator is next commanded. With an OE pin, the new board's outputs are
  enabled only if the robot is armed and no board left behind on the same pin
  is still live. If the new device can't be opened the controller stops.
  """
  @impl BB.Controller
  def handle_options(new_opts, %{device_opts: device_opts} = state) do
    case device_opts(new_opts) do
      ^device_opts -> {:ok, state}
      new_device_opts -> reopen_device(new_device_opts, new_opts[:oe_pin], state)
    end
  end

  defp reopen_device(device_opts, oe_pin, state) do
    unsafe_boards = leave_hardware(state, device_opts, oe_pin)

    PCA9685.release(state.device)

    open_device(%{
      state
      | device_opts: device_opts,
        oe_pin: oe_pin,
        armed?: BB.Safety.armed?(state.bb.robot),
        unsafe_boards: unsafe_boards
    })
  end

  defp open_device(state) do
    case PCA9685.acquire(acquire_opts(state)) do
      {:ok, device} ->
        state = %{state | device: device}
        register_for_disarm(state)
        {:ok, state}

      {:error, reason} ->
        {:stop, reason}
    end
  end

  # The device opens with OE already at the gate's level, so a disarmed robot's
  # outputs are never enabled, not even while the chip is being opened.
  defp acquire_opts(%{oe_pin: nil} = state), do: state.device_opts

  defp acquire_opts(state),
    do: Keyword.put(state.device_opts, :output_enabled, outputs_allowed?(state))

  defp device_opts(opts) do
    [
      bus: Keyword.fetch!(opts, :bus),
      address: Keyword.fetch!(opts, :address),
      pwm_freq: Keyword.get(opts, :pwm_freq, 50)
    ]
    |> maybe_add_oe_pin(opts[:oe_pin])
  end

  defp maybe_add_oe_pin(opts, nil), do: opts
  defp maybe_add_oe_pin(opts, oe_pin), do: Keyword.put(opts, :oe_pin, oe_pin)

  @impl BB.Controller
  def handle_call({:pulse_width, channel, microseconds}, _from, state) do
    result =
      state.device
      |> PCA9685.Device.pulse_width(channel, microseconds)
      |> to_bus_error(state)

    {:reply, result, state}
  end

  def handle_call(:output_enable, _from, %{oe_pin: nil, name: name} = state) do
    {:reply, {:error, %NoOutputEnablePin{controller: name}}, state}
  end

  def handle_call(:output_enable, _from, %{armed?: false} = state) do
    error = %NotArmed{robot: state.bb.robot, actuator: state.name, command: :output_enable}
    {:reply, {:error, error}, state}
  end

  def handle_call(:output_enable, _from, %{unsafe_boards: [board | _]} = state) do
    {:reply, {:error, previous_board_unsafe(state, board)}, state}
  end

  def handle_call(:output_enable, _from, state) do
    result = PCA9685.Device.output_enable(state.device)
    {:reply, result, state}
  end

  def handle_call(:output_disable, _from, %{oe_pin: nil, name: name} = state) do
    {:reply, {:error, %NoOutputEnablePin{controller: name}}, state}
  end

  def handle_call(:output_disable, _from, state) do
    result = PCA9685.Device.output_disable(state.device)
    {:reply, result, state}
  end

  def handle_call(:disarm, _from, state) do
    result = first_error([turn_off_all_through_device(state), disable_through_device(state)])
    {:reply, result, state}
  end

  def handle_call({:channel_off, channel}, _from, state) do
    result =
      state.device
      |> PCA9685.Device.channel_off(channel)
      |> to_bus_error(state)

    {:reply, result, state}
  end

  def handle_call(:i2c_device, _from, state) do
    {:reply, {:ok, Keyword.take(state.device_opts, [:bus, :address])}, state}
  end

  @doc """
  Enable outputs when the robot is armed, and disable them when it leaves
  `:armed`.

  The `[:state_machine]` topic also carries the runtime's operational
  transitions, so only the safety controller's states are acted on.
  """
  @impl BB.Controller
  def handle_info({:bb, [:state_machine], %Message{payload: %Transition{to: to}}}, state)
      when to in @safety_states do
    state = retry_unsafe_boards(%{state | armed?: to == :armed})
    report_failure(gate_outputs(state), state)
    {:noreply, state}
  end

  def handle_info(_message, state), do: {:noreply, state}

  @impl BB.Controller
  def terminate(_reason, state) do
    # A failed reopen in `handle_options/2` stops the controller with the
    # device it has already released still in its state.
    if Process.alive?(state.device), do: PCA9685.release(state.device)
    :ok
  end

  # Everything `disarm/1` needs to reach the chip without this process.
  defp register_for_disarm(state) do
    BB.Safety.register(__MODULE__,
      robot: state.bb.robot,
      path: state.bb.path,
      opts: [
        robot: state.bb.robot,
        name: state.name,
        bus: state.device_opts[:bus],
        address: state.device_opts[:address],
        oe_pin: state.oe_pin
      ]
    )
  end

  # A robot that has stopped has no registry left to look the name up in, which
  # raises rather than exits. Either way the hardware is reached directly.
  defp call_live(robot, name, request) do
    BBProcess.call(robot, name, request, @live_call_timeout)
  catch
    _kind, _reason -> :unreachable
  end

  defp turn_off_all_through_device(state),
    do: state.device |> PCA9685.Device.all_off() |> to_bus_error(state)

  defp to_bus_error(:ok, _state), do: :ok

  defp to_bus_error({:error, reason}, state) do
    {:error,
     %BusError{
       bus: state.device_opts[:bus],
       address: state.device_opts[:address],
       operation: :write,
       reason: reason
     }}
  end

  # The device holds the OE line, so while it is alive the pin can only be
  # driven through it - requesting the line again would fail as busy.
  defp disable_through_device(%{oe_pin: nil}), do: :ok

  defp disable_through_device(state) do
    case PCA9685.Device.output_disable(state.device) do
      :ok ->
        :ok

      {:error, reason} ->
        {:error, %OutputDisableFailed{controller: state.name, pin: state.oe_pin, reason: reason}}
    end
  end

  defp disable_directly(nil, _controller), do: :ok
  defp disable_directly(oe_pin, controller), do: Outputs.disable(oe_pin, controller)

  defp first_error(results), do: Enum.find(results, :ok, &match?({:error, _}, &1))

  defp leaves_hardware?(old_device_opts, new_device_opts) do
    hardware_keys = [:bus, :address, :oe_pin]
    Keyword.take(old_device_opts, hardware_keys) != Keyword.take(new_device_opts, hardware_keys)
  end

  # Returns the boards left behind that still can't be trusted to be off and
  # share the OE pin the controller is moving to. Enabling that pin would
  # enable them too.
  defp leave_hardware(state, new_device_opts, new_oe_pin) do
    new_board = Map.new(Keyword.take(new_device_opts, [:bus, :address]))

    carried =
      if new_oe_pin == state.oe_pin,
        do: Enum.reject(state.unsafe_boards, &(Map.take(&1, [:bus, :address]) == new_board)),
        else: []

    if leaves_hardware?(state.device_opts, new_device_opts),
      do: carried ++ make_old_hardware_safe(state, new_oe_pin),
      else: carried
  end

  # Runs while the old device is still open, so the old board is turned off and
  # its OE pin driven high through the device that holds both. Releasing the
  # device afterwards drives the pin high again and frees the line.
  defp make_old_hardware_safe(state, new_oe_pin) do
    all_off = turn_off_all_through_device(state)
    Enum.each([all_off, disable_through_device(state)], &warn_if_unsafe(&1, state))

    case all_off do
      {:error, reason} when not is_nil(new_oe_pin) and new_oe_pin == state.oe_pin ->
        board = %{
          bus: state.device_opts[:bus],
          address: state.device_opts[:address],
          reason: reason
        }

        report(state, previous_board_unsafe(state, board))
        [board]

      _off_or_not_sharing_the_pin ->
        []
    end
  end

  # Each arm is another chance to turn the boards left behind off, and to let
  # the outputs come on once they are.
  defp retry_unsafe_boards(%{armed?: true, unsafe_boards: [_ | _]} = state) do
    still_unsafe =
      Enum.flat_map(state.unsafe_boards, fn board ->
        case Outputs.turn_off_all(board.bus, board.address) do
          :ok ->
            []

          {:error, reason} ->
            board = %{board | reason: reason}
            report(state, previous_board_unsafe(state, board))
            [board]
        end
      end)

    %{state | unsafe_boards: still_unsafe}
  end

  defp retry_unsafe_boards(state), do: state

  # OE is active low and is the hardware arm gate: outputs are enabled only
  # while the robot is armed and no board left behind on the same pin is live.
  defp outputs_allowed?(%{armed?: true, unsafe_boards: []}), do: true
  defp outputs_allowed?(_state), do: false

  defp gate_outputs(%{oe_pin: nil}), do: :ok

  defp gate_outputs(state) do
    if outputs_allowed?(state), do: enable_outputs(state), else: disable_through_device(state)
  end

  defp enable_outputs(state) do
    case PCA9685.Device.output_enable(state.device) do
      :ok ->
        :ok

      {:error, reason} ->
        Logger.warning(
          "PCA9685 controller #{inspect(state.name)} could not enable its outputs: " <>
            inspect(reason)
        )
    end
  end

  defp report_failure({:error, error}, state), do: report(state, error)
  defp report_failure(_ok, _state), do: :ok

  defp report(state, error) do
    Logger.error(Exception.message(error))
    BB.Safety.report_error(state.bb.robot, state.bb.path, error)
  end

  defp previous_board_unsafe(state, board) do
    %PreviousBoardUnsafe{
      controller: state.name,
      bus: board.bus,
      address: board.address,
      oe_pin: state.oe_pin,
      reason: board.reason
    }
  end

  defp warn_if_unsafe(:ok, _state), do: :ok

  defp warn_if_unsafe({:error, error}, state) do
    Logger.warning(
      "PCA9685 controller #{inspect(state.name)} is leaving the board on " <>
        "#{state.device_opts[:bus]} at address " <>
        "0x#{Integer.to_string(state.device_opts[:address], 16)} without making it safe: " <>
        Exception.message(error)
    )
  end
end
