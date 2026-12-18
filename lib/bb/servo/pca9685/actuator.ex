# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Servo.PCA9685.Actuator do
  @moduledoc """
  An actuator that uses a PCA9685 controller to drive a servo.

  Configuration is derived from the joint's `motor_profile` injected by
  `BB.Actuator.Server`:

  - Position limits from `motor_profile.motor_lower` / `motor_upper`
  - Velocity limit from `motor_profile.motor_velocity_limit`
  - PWM range maps linearly to the motor's position range
    (`motor_lower → min_pulse`, `motor_upper → max_pulse`)

  When a position command is received, the actuator:
  1. Clamps the position to motor limits
  2. Converts to PWM pulse width
  3. Sends PWM command to the PCA9685 controller
  4. Publishes a `BB.Message.Actuator.BeginMotion` via
     `BB.Actuator.publish_begin_motion/3` (which handles the
     motor → joint-space conversion)

  A `BB.Message.Actuator.Command.Stop` turns the channel fully off, leaving the
  servo unpowered and free to backdrive.

  If the chip doesn't acknowledge either write, the command is refused with a
  `BB.Error.Hardware.BusError` and logged, nothing is published, and the
  actuator carries on. A `delivery: :pubsub` caller gets the error back, and a
  `delivery: :direct` caller that set `reply_on_reject?: true` is sent
  `{:bb, :command_rejected, ...}`; under `:broadcast` it reaches only the log.

  ## Example DSL Usage

      controllers do
        controller :pca9685, {BB.Servo.PCA9685.Controller, bus: "i2c-1", address: 0x40}
      end

      joint :shoulder do
        type :revolute

        limit lower: ~u(-45 degree),
              upper: ~u(45 degree),
              effort: ~u(1 newton_meter),
              velocity: ~u(60 degree_per_second)

        actuator :shoulder_servo, {BB.Servo.PCA9685.Actuator, channel: 0, controller: :pca9685}

        sensor :shoulder_feedback,
               {BB.Sensor.OpenLoopPositionEstimator, actuator: :shoulder_servo}
      end

  ## Position feedback

  An RC servo has no return path, so this driver declares no
  `c:BB.Actuator.capabilities/1` - it writes PWM and reads nothing. The
  `BB.Sensor.OpenLoopPositionEstimator` alongside it isn't decoration: it turns
  the `BeginMotion` message published above into `BB.Message.Sensor.JointState`,
  which is the only thing `BB.Robot.State` is written from. Leave it out and the
  joint reads as parked at its initial position however far the servo travels;
  `BB.Dsl` warns at compile time when it finds one.
  """
  use BB.Actuator,
    options_schema: [
      channel: [
        type: {:in, 0..15},
        doc: "The PCA9685 channel (0-15)",
        required: true
      ],
      controller: [
        type: :atom,
        doc: "Name of the PCA9685 controller in the robot's registry",
        required: true
      ],
      min_pulse: [
        type: :pos_integer,
        doc: "The minimum PWM pulse that can be sent to the servo (µs)",
        default: 500
      ],
      max_pulse: [
        type: :pos_integer,
        doc: "The maximum PWM pulse that can be sent to the servo (µs)",
        default: 2500
      ]
    ]

  alias BB.Error.Invalid.JointConfig, as: JointConfigError
  alias BB.Message
  alias BB.Message.Actuator.Command
  alias BB.Process, as: BBProcess
  alias BB.Servo.PCA9685.Outputs

  require Logger

  @live_call_timeout 1_000

  @doc """
  Turn this servo's channel fully off, stopping its pulse train.

  Called by `BB.Safety.Controller` when the robot is disarmed or crashes, with
  the opts registered in `init/1`: the robot, the controller's name, the
  channel, and the bus and address the controller was driving when this
  actuator started.

  A live controller does the write itself, through its `PCA9685.Device`. If
  it is dead, doesn't answer within #{@live_call_timeout}ms, or fails, the
  channel is turned off over a fresh I2C connection opened from the registered
  opts.

  Returns `:ok` only when the chip acknowledged the write; otherwise a
  `BB.Error.Hardware.BusError`, and the robot goes to `:error`. The controller's
  own `disarm/1` turns every channel off as well - see
  `BB.Servo.PCA9685.Controller` for what that covers and its limits.
  """
  @impl BB.Actuator
  def disarm(opts) do
    channel = Keyword.fetch!(opts, :channel)

    case call_live(Keyword.fetch!(opts, :robot), Keyword.fetch!(opts, :controller), channel) do
      :ok ->
        :ok

      _unreachable_or_failed ->
        Outputs.turn_off_channel(
          Keyword.fetch!(opts, :bus),
          Keyword.fetch!(opts, :address),
          channel
        )
    end
  end

  @impl BB.Actuator
  def init(opts) do
    with {:ok, state} <- build_state(opts),
         {:ok, i2c_device} <- BBProcess.call(state.bb.robot, state.controller, :i2c_device),
         :ok <- register_for_disarm(state, i2c_device),
         :ok <- set_initial_position(state) do
      {:ok, state}
    else
      {:error, reason} -> {:stop, reason}
    end
  end

  @impl BB.Actuator
  def handle_options(new_opts, state) do
    motor_profile = Keyword.fetch!(new_opts, :motor_profile)
    motor_range = motor_profile.motor_upper - motor_profile.motor_lower

    {:ok,
     %{
       state
       | motor_profile: motor_profile,
         motor_range: motor_range,
         current_motor_angle: clamp_motor_angle(state.current_motor_angle, motor_profile)
     }}
  end

  defp build_state(opts) do
    opts = Map.new(opts)
    [name, joint_name | _] = Enum.reverse(opts.bb.path)
    motor_profile = opts.motor_profile

    min_pulse = Map.get(opts, :min_pulse, 500)
    max_pulse = Map.get(opts, :max_pulse, 2500)

    with :ok <- validate_motor_profile(motor_profile, joint_name) do
      motor_range = motor_profile.motor_upper - motor_profile.motor_lower
      initial_pulse = (max_pulse + min_pulse) / 2

      state = %{
        bb: opts.bb,
        channel: opts.channel,
        controller: opts.controller,
        min_pulse: min_pulse,
        max_pulse: max_pulse,
        motor_profile: motor_profile,
        motor_range: motor_range,
        pulse_range: max_pulse - min_pulse,
        current_pulse: initial_pulse,
        current_motor_angle: motor_profile.motor_initial_position,
        name: name,
        joint_name: joint_name
      }

      {:ok, state}
    end
  end

  defp validate_motor_profile(%{motor_lower: nil}, joint_name) do
    {:error,
     %JointConfigError{
       joint: joint_name,
       field: :lower,
       value: nil,
       message: "Joint must have a lower limit defined for servo control"
     }}
  end

  defp validate_motor_profile(%{motor_upper: nil}, joint_name) do
    {:error,
     %JointConfigError{
       joint: joint_name,
       field: :upper,
       value: nil,
       message: "Joint must have an upper limit defined for servo control"
     }}
  end

  defp validate_motor_profile(%{motor_velocity_limit: nil}, joint_name) do
    {:error,
     %JointConfigError{
       joint: joint_name,
       field: :velocity,
       value: nil,
       message: "Joint must have a velocity limit defined for servo control"
     }}
  end

  defp validate_motor_profile(_profile, _joint_name), do: :ok

  defp set_initial_position(state) do
    pulse = round(state.current_pulse)

    BBProcess.call(state.bb.robot, state.controller, {:pulse_width, state.channel, pulse})
  end

  # This driver implements position commands, and stops by cutting the pulse train. Declaring that here means anything
  # else is refused by the framework with a structured error, rather than
  # reaching the catch-all below and being silently dropped.
  @impl BB.Actuator
  def command_payloads(_opts), do: [Command.Position, Command.Stop]

  @impl BB.Actuator
  def handle_command(%Message{payload: %Command.Position{} = cmd}, state) do
    do_set_position(cmd.position, cmd.command_id, state)
  end

  # `Stop` means cease travelling and become passive — the counterpart to `Hold`,
  # which maintains position. Cutting the pulse train leaves an RC servo unpowered
  # and free to backdrive, which is exactly that. Same primitive `disarm/1` uses.
  #
  # This is not the safety path: making hardware safe is `disarm/1`.
  def handle_command(%Message{payload: %Command.Stop{}}, state) do
    case BBProcess.call(state.bb.robot, state.controller, {:channel_off, state.channel}) do
      :ok -> {:noreply, state}
      {:error, error} -> refuse_failed_write(error, "turn its channel off", state)
    end
  end

  def handle_command(%Message{}, state), do: {:noreply, state}

  defp do_set_position(motor_angle, command_id, state) when is_integer(motor_angle),
    do: do_set_position(motor_angle * 1.0, command_id, state)

  defp do_set_position(motor_angle, command_id, state) do
    clamped_motor_angle = clamp_motor_angle(motor_angle, state.motor_profile)
    new_pulse = motor_angle_to_pulse(clamped_motor_angle, state)

    case BBProcess.call(
           state.bb.robot,
           state.controller,
           {:pulse_width, state.channel, new_pulse}
         ) do
      :ok ->
        travel_distance = abs(state.current_motor_angle - clamped_motor_angle)

        travel_time_ms =
          round(travel_distance / state.motor_profile.motor_velocity_limit * 1000)

        expected_arrival = System.monotonic_time(:millisecond) + travel_time_ms

        message_opts =
          [
            initial_position: state.current_motor_angle,
            target_position: clamped_motor_angle,
            expected_arrival: expected_arrival,
            command_type: :position
          ]
          |> maybe_add_opt(:command_id, command_id)

        BB.Actuator.publish_begin_motion(state.bb.robot, state.bb.path, message_opts)

        {:noreply, %{state | current_pulse: new_pulse, current_motor_angle: clamped_motor_angle}}

      {:error, error} ->
        refuse_failed_write(error, "set its pulse width", state)
    end
  end

  # Replying with the error, rather than stopping, is what lets the caller hear
  # about it: `BB.Actuator.Server` passes a `{:stop, ...}` on to nobody.
  defp refuse_failed_write(error, action, state) do
    Logger.warning(
      "PCA9685 actuator #{inspect(state.name)} could not #{action}: " <>
        Exception.message(error)
    )

    {:reply, {:error, error}, state}
  end

  defp maybe_add_opt(opts, _key, nil), do: opts
  defp maybe_add_opt(opts, key, value), do: Keyword.put(opts, key, value)

  defp clamp_motor_angle(motor_angle, %{motor_lower: lower, motor_upper: upper}) do
    motor_angle
    |> max(lower)
    |> min(upper)
  end

  # Motor-space angle maps linearly to PWM pulse width: motor_lower → min_pulse,
  # motor_upper → max_pulse.
  defp motor_angle_to_pulse(motor_angle, state) do
    normalised = (motor_angle - state.motor_profile.motor_lower) / state.motor_range
    round(state.min_pulse + normalised * state.pulse_range)
  end

  # Everything `disarm/1` needs to reach the chip without the controller, so
  # registered before the first pulse goes out.
  defp register_for_disarm(state, i2c_device) do
    BB.Safety.register(__MODULE__,
      robot: state.bb.robot,
      path: state.bb.path,
      opts:
        [robot: state.bb.robot, controller: state.controller, channel: state.channel] ++
          i2c_device
    )
  end

  # A robot that has stopped has no registry left to look the controller up in,
  # which raises rather than exits. Either way the hardware is reached directly.
  defp call_live(robot, controller, channel) do
    BBProcess.call(robot, controller, {:channel_off, channel}, @live_call_timeout)
  catch
    _kind, _reason -> :unreachable
  end
end
