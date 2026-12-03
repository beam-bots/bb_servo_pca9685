# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Servo.PCA9685.ControllerTest do
  use ExUnit.Case, async: true
  use Mimic

  import ExUnit.CaptureLog

  setup :verify_on_exit!

  # `init/1` registers with `BB.Safety` and subscribes to the robot's state
  # machine, both of which need a running robot - and there is none here. It
  # starts disarmed, as a robot does.
  setup do
    stub(BB.Safety, :register, fn _module, _opts -> :ok end)
    stub(BB.Safety, :armed?, fn TestRobot -> false end)
    stub(BB.PubSub, :subscribe, fn TestRobot, [:state_machine], _opts -> {:ok, self()} end)
    stub(PCA9685.Device, :output_enable, fn _device -> :ok end)
    stub(PCA9685.Device, :output_disable, fn _device -> :ok end)
    stub(PCA9685.Device, :all_off, fn _device -> :ok end)
    stub(PCA9685.Device, :channel_off, fn _device, _channel -> :ok end)
    :ok
  end

  alias BB.Error.Hardware.BusError
  alias BB.Error.Hardware.NoOutputEnablePin
  alias BB.Error.Hardware.OutputDisableFailed
  alias BB.Error.Hardware.PreviousBoardUnsafe
  alias BB.Error.State.NotArmed
  alias BB.Message
  alias BB.Servo.PCA9685.Controller
  alias BB.StateMachine.Transition

  defmodule ReplyStub do
    @moduledoc false
    use GenServer

    def start_link({test_pid, reply, name}),
      do: GenServer.start_link(__MODULE__, {test_pid, reply}, name: name)

    @impl GenServer
    def init(state), do: {:ok, state}

    @impl GenServer
    def handle_call(request, _from, {test_pid, reply} = state) do
      send(test_pid, {:called, request})
      {:reply, reply, state}
    end
  end

  @controller_name :test_pca9685

  # Every step is sent before the call under test returns, so the mailbox
  # already holds them all, in order.
  defp steps_received do
    receive do
      {:step, step} -> [step | steps_received()]
    after
      0 -> []
    end
  end

  # The context `BB.Controller.Server` passes: the robot and the path, and no
  # name - the controller's name is the last element of its path.
  defp default_bb_context do
    %{robot: TestRobot, path: [@controller_name]}
  end

  defp default_opts do
    [
      bb: default_bb_context(),
      bus: "i2c-1",
      address: 0x40
    ]
  end

  defp transition(from, to),
    do: {:bb, [:state_machine], Message.new!(Transition, :state_machine, from: from, to: to)}

  defp stub_pca9685_success do
    stub(PCA9685, :acquire, fn _opts -> {:ok, self()} end)
    stub(PCA9685, :release, fn _pid -> :ok end)
    stub(PCA9685.Device, :pulse_width, fn _pid, _channel, _us -> :ok end)
    stub(PCA9685.Device, :output_enable, fn _pid -> :ok end)
    stub(PCA9685.Device, :output_disable, fn _pid -> :ok end)
    stub(BB.Safety, :register, fn _module, _opts -> :ok end)
  end

  describe "init/1" do
    test "succeeds with valid options" do
      stub_pca9685_success()

      assert {:ok, state} = Controller.init(default_opts())

      assert state.bb == default_bb_context()
      assert is_pid(state.device)
      assert state.oe_pin == nil
    end

    test "passes correct options to PCA9685.acquire" do
      test_pid = self()

      expect(PCA9685, :acquire, fn opts ->
        send(test_pid, {:acquire_opts, opts})
        {:ok, self()}
      end)

      Controller.init(default_opts())

      assert_receive {:acquire_opts, opts}
      assert opts[:bus] == "i2c-1"
      assert opts[:address] == 0x40
      assert opts[:pwm_freq] == 50
    end

    test "uses custom pwm_freq when provided" do
      test_pid = self()

      expect(PCA9685, :acquire, fn opts ->
        send(test_pid, {:acquire_opts, opts})
        {:ok, self()}
      end)

      opts = Keyword.put(default_opts(), :pwm_freq, 60)
      Controller.init(opts)

      assert_receive {:acquire_opts, acquire_opts}
      assert acquire_opts[:pwm_freq] == 60
    end

    test "includes oe_pin when provided" do
      test_pid = self()

      expect(PCA9685, :acquire, fn opts ->
        send(test_pid, {:acquire_opts, opts})
        {:ok, self()}
      end)

      opts = Keyword.put(default_opts(), :oe_pin, 25)
      {:ok, state} = Controller.init(opts)

      assert_receive {:acquire_opts, acquire_opts}
      assert acquire_opts[:oe_pin] == 25
      assert state.oe_pin == 25
    end

    test "registers everything disarm/1 needs to reach the chip without it" do
      stub_pca9685_success()
      test_pid = self()

      expect(BB.Safety, :register, fn Controller, opts ->
        send(test_pid, {:registered, opts})
        :ok
      end)

      {:ok, _state} = Controller.init(Keyword.put(default_opts(), :oe_pin, 17))

      assert_received {:registered, registration}
      assert registration[:robot] == TestRobot
      assert registration[:path] == [@controller_name]

      assert Enum.sort(registration[:opts]) ==
               Enum.sort(
                 robot: TestRobot,
                 name: @controller_name,
                 bus: "i2c-1",
                 address: 0x40,
                 oe_pin: 17
               )
    end

    test "fails when PCA9685.acquire fails" do
      stub(PCA9685, :acquire, fn _opts -> {:error, :device_not_found} end)

      assert {:stop, :device_not_found} = Controller.init(default_opts())
    end

    test "fails with missing required options" do
      stub_pca9685_success()

      assert_raise KeyError, fn ->
        Controller.init(bb: default_bb_context())
      end
    end
  end

  describe "handle_call {:pulse_width, channel, microseconds}" do
    setup do
      stub_pca9685_success()
      {:ok, state} = Controller.init(default_opts())
      {:ok, state: state}
    end

    test "delegates to PCA9685.Device.pulse_width", %{state: state} do
      test_pid = self()

      expect(PCA9685.Device, :pulse_width, fn pid, channel, us ->
        send(test_pid, {:pulse_width, pid, channel, us})
        :ok
      end)

      Controller.handle_call({:pulse_width, 5, 1500}, self(), state)

      assert_receive {:pulse_width, _pid, 5, 1500}
    end

    test "returns the result from PCA9685.Device", %{state: state} do
      stub(PCA9685.Device, :pulse_width, fn _pid, _ch, _us -> :ok end)

      assert {:reply, :ok, _state} =
               Controller.handle_call({:pulse_width, 0, 1000}, self(), state)
    end

    test "reports a write the chip doesn't acknowledge as a bus error", %{state: state} do
      stub(PCA9685.Device, :pulse_width, fn _pid, _ch, _us -> {:error, :i2c_nak} end)

      assert {:reply,
              {:error,
               %BusError{bus: "i2c-1", address: 0x40, operation: :write, reason: :i2c_nak}},
              _state} = Controller.handle_call({:pulse_width, 0, 1000}, self(), state)
    end
  end

  describe "handle_call :output_enable" do
    test "returns error when oe_pin not configured" do
      stub_pca9685_success()
      {:ok, state} = Controller.init(default_opts())

      assert {:reply, {:error, %NoOutputEnablePin{controller: @controller_name}}, _state} =
               Controller.handle_call(:output_enable, self(), state)
    end

    test "delegates to PCA9685.Device when oe_pin configured and the robot is armed" do
      test_pid = self()

      stub(PCA9685, :acquire, fn _opts -> {:ok, self()} end)
      stub(BB.Safety, :armed?, fn TestRobot -> true end)

      opts = Keyword.put(default_opts(), :oe_pin, 25)
      {:ok, state} = Controller.init(opts)

      expect(PCA9685.Device, :output_enable, fn _pid ->
        send(test_pid, :output_enable_called)
        :ok
      end)

      Controller.handle_call(:output_enable, self(), state)

      assert_received :output_enable_called
    end
  end

  describe "handle_call :output_disable" do
    test "returns error when oe_pin not configured" do
      stub_pca9685_success()
      {:ok, state} = Controller.init(default_opts())

      assert {:reply, {:error, %NoOutputEnablePin{controller: @controller_name}}, _state} =
               Controller.handle_call(:output_disable, self(), state)
    end

    test "delegates to PCA9685.Device when oe_pin configured" do
      test_pid = self()

      stub(PCA9685, :acquire, fn _opts -> {:ok, self()} end)

      expect(PCA9685.Device, :output_disable, fn _pid ->
        send(test_pid, :output_disable_called)
        :ok
      end)

      opts = Keyword.put(default_opts(), :oe_pin, 25)
      {:ok, state} = Controller.init(opts)

      Controller.handle_call(:output_disable, self(), state)

      assert_receive :output_disable_called
    end
  end

  describe "handle_options/2" do
    setup do
      stub_pca9685_success()
      reject(Circuits.I2C, :open, 1)
      {:ok, state} = Controller.init(default_opts())
      {:ok, state: state}
    end

    test "makes the old board safe through its device before opening the new one" do
      {:ok, state} = Controller.init(Keyword.put(default_opts(), :oe_pin, 17))
      old_device = state.device
      test_pid = self()

      expect(PCA9685.Device, :all_off, fn ^old_device ->
        send(test_pid, {:step, :old_board_off})
        :ok
      end)

      expect(PCA9685.Device, :output_disable, fn ^old_device ->
        send(test_pid, {:step, :old_oe_high})
        :ok
      end)

      expect(PCA9685, :release, fn ^old_device ->
        send(test_pid, {:step, :old_device_released})
        :ok
      end)

      expect(PCA9685, :acquire, fn opts ->
        send(test_pid, {:step, {:acquired, opts[:address]}})
        {:ok, self()}
      end)

      new_opts = default_opts() |> Keyword.put(:oe_pin, 17) |> Keyword.put(:address, 0x41)

      assert {:ok, _state} = Controller.handle_options(new_opts, state)

      assert steps_received() == [
               :old_board_off,
               :old_oe_high,
               :old_device_released,
               {:acquired, 0x41}
             ]
    end

    test "makes the old board safe when only the OE pin changes" do
      {:ok, state} = Controller.init(Keyword.put(default_opts(), :oe_pin, 17))
      old_device = state.device

      expect(PCA9685.Device, :all_off, fn ^old_device -> :ok end)
      expect(PCA9685.Device, :output_disable, fn ^old_device -> :ok end)

      new_opts = Keyword.put(default_opts(), :oe_pin, 18)

      assert {:ok, new_state} = Controller.handle_options(new_opts, state)
      assert new_state.oe_pin == 18
    end

    test "logs an old board it can't reach, and still switches", %{state: state} do
      expect(PCA9685.Device, :all_off, fn _device -> {:error, :i2c_nak} end)

      new_opts = Keyword.put(default_opts(), :address, 0x41)

      {result, log} = with_log(fn -> Controller.handle_options(new_opts, state) end)

      assert {:ok, new_state} = result
      assert new_state.device_opts[:address] == 0x41
      assert log =~ "i2c-1"
      assert log =~ "0x40"
      assert log =~ "write failed - :i2c_nak"
    end

    test "leaves the board alone when only the PWM frequency changes", %{state: state} do
      reject(PCA9685.Device, :all_off, 1)
      reject(PCA9685.Device, :output_disable, 1)
      test_pid = self()

      expect(PCA9685, :acquire, fn opts ->
        send(test_pid, {:acquired, opts[:pwm_freq]})
        {:ok, self()}
      end)

      new_opts = Keyword.put(default_opts(), :pwm_freq, 60)

      assert {:ok, _state} = Controller.handle_options(new_opts, state)
      assert_received {:acquired, 60}
    end

    test "keeps the device when the device options are unchanged", %{state: state} do
      reject(PCA9685, :release, 1)
      reject(PCA9685, :acquire, 1)

      assert {:ok, ^state} = Controller.handle_options(default_opts(), state)
    end

    test "reopens the device at a new address", %{state: state} do
      test_pid = self()
      new_device = spawn(fn -> :ok end)

      expect(PCA9685, :release, fn pid ->
        send(test_pid, {:release, pid})
        :ok
      end)

      expect(PCA9685, :acquire, fn opts ->
        send(test_pid, {:acquire_opts, opts})
        {:ok, new_device}
      end)

      new_opts = Keyword.put(default_opts(), :address, 0x41)

      assert {:ok, new_state} = Controller.handle_options(new_opts, state)
      assert_received {:release, released}
      assert released == state.device
      assert_received {:acquire_opts, acquire_opts}
      assert acquire_opts[:address] == 0x41
      assert new_state.device == new_device
    end

    test "reopens the device on a new bus", %{state: state} do
      test_pid = self()

      expect(PCA9685, :acquire, fn opts ->
        send(test_pid, {:acquire_opts, opts})
        {:ok, self()}
      end)

      new_opts = Keyword.put(default_opts(), :bus, "i2c-2")

      assert {:ok, _state} = Controller.handle_options(new_opts, state)
      assert_received {:acquire_opts, acquire_opts}
      assert acquire_opts[:bus] == "i2c-2"
    end

    test "re-registers for disarm at the new address", %{state: state} do
      test_pid = self()

      expect(BB.Safety, :register, fn Controller, registration ->
        send(test_pid, {:registered, registration[:opts]})
        :ok
      end)

      new_opts = Keyword.put(default_opts(), :address, 0x41)

      assert {:ok, _state} = Controller.handle_options(new_opts, state)
      assert_received {:registered, disarm_opts}
      assert disarm_opts[:address] == 0x41
    end

    test "stops when the new device can't be opened", %{state: state} do
      stub(PCA9685, :acquire, fn _opts -> {:error, :device_not_found} end)

      new_opts = Keyword.put(default_opts(), :address, 0x41)

      assert {:stop, :device_not_found} = Controller.handle_options(new_opts, state)
    end
  end

  describe "output enable gate" do
    setup do
      stub(PCA9685, :acquire, fn _opts -> {:ok, self()} end)
      stub(PCA9685, :release, fn _device -> :ok end)
      stub(Circuits.I2C, :open, fn _bus -> {:ok, :bus} end)
      stub(Circuits.I2C, :write, fn :bus, _address, _data -> :ok end)
      stub(Circuits.I2C, :close, fn :bus -> :ok end)
      :ok
    end

    defp oe_opts, do: Keyword.put(default_opts(), :oe_pin, 17)

    defp armed_state do
      stub(BB.Safety, :armed?, fn TestRobot -> true end)
      {:ok, state} = Controller.init(oe_opts())
      state
    end

    defp expect_acquire_opts do
      test_pid = self()

      expect(PCA9685, :acquire, fn opts ->
        send(test_pid, {:acquire_opts, opts})
        {:ok, spawn(fn -> :ok end)}
      end)
    end

    test "opens the device with outputs disabled while the robot is disarmed" do
      expect_acquire_opts()
      reject(PCA9685.Device, :output_enable, 1)

      assert {:ok, _state} = Controller.init(oe_opts())
      assert_received {:acquire_opts, opts}
      assert opts[:output_enabled] == false
    end

    test "opens the device with outputs enabled while the robot is armed" do
      stub(BB.Safety, :armed?, fn TestRobot -> true end)
      expect_acquire_opts()

      assert {:ok, _state} = Controller.init(oe_opts())
      assert_received {:acquire_opts, opts}
      assert opts[:output_enabled] == true
    end

    test "without an OE pin, opens the device without choosing whether outputs are enabled" do
      expect_acquire_opts()

      assert {:ok, _state} = Controller.init(default_opts())
      assert_received {:acquire_opts, opts}
      refute Keyword.has_key?(opts, :output_enabled)
    end

    test "reopens the device with outputs disabled while the robot is disarmed" do
      {:ok, state} = Controller.init(oe_opts())
      expect_acquire_opts()

      assert {:ok, _state} =
               Controller.handle_options(Keyword.put(oe_opts(), :address, 0x41), state)

      assert_received {:acquire_opts, opts}
      assert opts[:output_enabled] == false
    end

    test "subscribes to the robot's state machine before reading whether it is armed" do
      test_pid = self()

      expect(BB.PubSub, :subscribe, fn TestRobot, [:state_machine], opts ->
        send(test_pid, {:step, {:subscribed, opts[:message_types]}})
        {:ok, test_pid}
      end)

      expect(BB.Safety, :armed?, fn TestRobot ->
        send(test_pid, {:step, :read_armed})
        false
      end)

      {:ok, _state} = Controller.init(oe_opts())

      assert steps_received() == [{:subscribed, [Transition]}, :read_armed]
    end

    test "enables outputs when the robot is armed" do
      {:ok, state} = Controller.init(oe_opts())
      device = state.device
      expect(PCA9685.Device, :output_enable, fn ^device -> :ok end)

      assert {:noreply, _state} = Controller.handle_info(transition(:disarmed, :armed), state)
    end

    for to <- [:disarming, :disarmed, :error] do
      test "disables outputs when the robot moves to #{inspect(to)}" do
        state = armed_state()
        device = state.device
        expect(PCA9685.Device, :output_disable, fn ^device -> :ok end)
        reject(PCA9685.Device, :output_enable, 1)

        assert {:noreply, _state} =
                 Controller.handle_info(transition(:armed, unquote(to)), state)
      end
    end

    test "ignores the runtime's operational transitions" do
      state = armed_state()
      reject(PCA9685.Device, :output_enable, 1)
      reject(PCA9685.Device, :output_disable, 1)

      assert {:noreply, ^state} = Controller.handle_info(transition(:idle, :executing), state)
    end

    test "reports outputs it can't disable when the robot leaves :armed" do
      state = armed_state()
      expect(PCA9685.Device, :output_disable, fn _device -> {:error, :gpio_fault} end)

      expect(BB.Safety, :report_error, fn TestRobot,
                                          [@controller_name],
                                          %OutputDisableFailed{pin: 17} ->
        :ok
      end)

      with_log(fn -> Controller.handle_info(transition(:armed, :disarming), state) end)
    end

    test "reopens the device with outputs enabled while armed" do
      state = armed_state()
      expect_acquire_opts()

      new_opts = Keyword.put(oe_opts(), :address, 0x41)

      assert {:ok, _state} = Controller.handle_options(new_opts, state)
      assert_received {:acquire_opts, opts}
      assert opts[:output_enabled] == true
    end

    test "opens the new board disabled after a switch that left an unsafe board on the same OE pin" do
      state = armed_state()
      old_device = state.device
      expect_acquire_opts()
      expect(PCA9685.Device, :all_off, fn ^old_device -> {:error, :i2c_nak} end)
      reject(PCA9685.Device, :output_enable, 1)
      expect(PCA9685.Device, :output_disable, fn ^old_device -> :ok end)

      expect(BB.Safety, :report_error, fn TestRobot,
                                          [@controller_name],
                                          %PreviousBoardUnsafe{
                                            bus: "i2c-1",
                                            address: 0x40,
                                            oe_pin: 17,
                                            reason: %BusError{operation: :write, reason: :i2c_nak}
                                          } ->
        :ok
      end)

      new_opts = Keyword.put(oe_opts(), :address, 0x41)

      {result, log} = with_log(fn -> Controller.handle_options(new_opts, state) end)

      assert {:ok, _state} = result
      assert_received {:acquire_opts, opts}
      assert opts[:output_enabled] == false
      assert log =~ "0x40"
    end

    test "enables a switch's new board on the next arm once the old board can be turned off" do
      state = armed_state()
      new_device = spawn(fn -> :ok end)
      stub(PCA9685, :acquire, fn _opts -> {:ok, new_device} end)
      stub(BB.Safety, :report_error, fn _robot, _path, _error -> :ok end)
      expect(PCA9685.Device, :all_off, fn _old_device -> {:error, :i2c_nak} end)

      {{:ok, state}, _log} =
        with_log(fn ->
          Controller.handle_options(Keyword.put(oe_opts(), :address, 0x41), state)
        end)

      {:noreply, state} = Controller.handle_info(transition(:armed, :disarming), state)

      expect(Circuits.I2C, :write, fn :bus, 0x40, <<0xFD, 0x10>> -> :ok end)
      expect(PCA9685.Device, :output_enable, fn ^new_device -> :ok end)

      assert {:noreply, _state} = Controller.handle_info(transition(:disarmed, :armed), state)
    end

    test "refuses a manual output enable while the robot is disarmed" do
      {:ok, state} = Controller.init(oe_opts())
      reject(PCA9685.Device, :output_enable, 1)

      assert {:reply, {:error, %NotArmed{robot: TestRobot}}, _state} =
               Controller.handle_call(:output_enable, self(), state)
    end

    test "without an OE pin, never touches the output enable" do
      stub(BB.Safety, :armed?, fn TestRobot -> true end)
      reject(PCA9685.Device, :output_enable, 1)
      reject(PCA9685.Device, :output_disable, 1)

      {:ok, state} = Controller.init(default_opts())
      {:noreply, state} = Controller.handle_info(transition(:disarmed, :armed), state)
      {:noreply, _state} = Controller.handle_info(transition(:armed, :disarming), state)
    end
  end

  describe "terminate/2" do
    test "releases the PCA9685 device" do
      test_pid = self()

      stub(PCA9685, :acquire, fn _opts -> {:ok, self()} end)

      expect(PCA9685, :release, fn pid ->
        send(test_pid, {:release, pid})
        :ok
      end)

      {:ok, state} = Controller.init(default_opts())
      Controller.terminate(:normal, state)

      assert_receive {:release, _pid}
    end

    test "skips a device that has already been released" do
      released_device = spawn(fn -> :ok end)
      ref = Process.monitor(released_device)
      assert_receive {:DOWN, ^ref, :process, _pid, _reason}

      stub(PCA9685, :acquire, fn _opts -> {:ok, released_device} end)
      stub(BB.Safety, :register, fn _module, _opts -> :ok end)
      reject(PCA9685, :release, 1)

      {:ok, state} = Controller.init(default_opts())

      assert :ok = Controller.terminate(:normal, state)
    end
  end

  describe "disarm/1 with the controller gone" do
    # `TestRobot` has no registry, so a real `BB.Process.call/4` can't reach the
    # controller - the situation after a crash or once the robot has stopped.
    defp disarm_opts(overrides \\ []) do
      Keyword.merge(
        [robot: TestRobot, name: @controller_name, bus: "i2c-1", address: 0x40, oe_pin: nil],
        overrides
      )
    end

    test "turns every channel fully off over a fresh I2C connection" do
      expect(Circuits.I2C, :open, fn "i2c-1" -> {:ok, :bus} end)
      # ALL_LED_OFF_H with the full-OFF bit set.
      expect(Circuits.I2C, :write, fn :bus, 0x40, <<0xFD, 0x10>> -> :ok end)
      expect(Circuits.I2C, :close, fn :bus -> :ok end)
      reject(Circuits.GPIO, :open, 3)

      assert :ok = Controller.disarm(disarm_opts())
    end

    test "also drives the OE pin high when one is configured" do
      expect(Circuits.I2C, :open, fn "i2c-1" -> {:ok, :bus} end)
      expect(Circuits.I2C, :write, fn :bus, 0x40, <<0xFD, 0x10>> -> :ok end)
      expect(Circuits.I2C, :close, fn :bus -> :ok end)
      expect(Circuits.GPIO, :open, fn 17, :output, [initial_value: 1] -> {:ok, :oe} end)
      expect(Circuits.GPIO, :close, fn :oe -> :ok end)

      assert :ok = Controller.disarm(disarm_opts(oe_pin: 17))
    end

    test "still drives the OE pin high when the bus can't be opened, and reports the bus" do
      expect(Circuits.I2C, :open, fn "i2c-1" -> {:error, :enoent} end)
      expect(Circuits.GPIO, :open, fn 17, :output, [initial_value: 1] -> {:ok, :oe} end)
      expect(Circuits.GPIO, :close, fn :oe -> :ok end)

      assert {:error, %BusError{bus: "i2c-1", address: 0x40, operation: :open, reason: :enoent}} =
               Controller.disarm(disarm_opts(oe_pin: 17))
    end

    test "reports a write the chip doesn't acknowledge" do
      expect(Circuits.I2C, :open, fn "i2c-1" -> {:ok, :bus} end)
      expect(Circuits.I2C, :write, fn :bus, 0x40, _data -> {:error, :i2c_nak} end)
      expect(Circuits.I2C, :close, fn :bus -> :ok end)

      assert {:error, %BusError{operation: :write, reason: :i2c_nak}} =
               Controller.disarm(disarm_opts())
    end

    test "reports an OE pin it can't drive" do
      expect(Circuits.I2C, :open, fn "i2c-1" -> {:ok, :bus} end)
      expect(Circuits.I2C, :write, fn :bus, 0x40, <<0xFD, 0x10>> -> :ok end)
      expect(Circuits.I2C, :close, fn :bus -> :ok end)
      expect(Circuits.GPIO, :open, fn 17, :output, [initial_value: 1] -> {:error, :busy} end)

      assert {:error, %OutputDisableFailed{controller: @controller_name, pin: 17, reason: :busy}} =
               Controller.disarm(disarm_opts(oe_pin: 17))
    end

    test "falls back to the hardware when a live controller doesn't answer" do
      expect(BB.Process, :call, fn TestRobot, @controller_name, :disarm, timeout ->
        exit({:timeout, {GenServer, :call, [@controller_name, :disarm, timeout]}})
      end)

      expect(Circuits.I2C, :open, fn "i2c-1" -> {:ok, :bus} end)
      expect(Circuits.I2C, :write, fn :bus, 0x40, <<0xFD, 0x10>> -> :ok end)
      expect(Circuits.I2C, :close, fn :bus -> :ok end)

      assert :ok = Controller.disarm(disarm_opts())
    end
  end

  describe "disarm/1 with a live controller" do
    setup do
      robot = :"pca9685_robot_#{System.unique_integer([:positive])}"
      start_supervised!({Registry, keys: :unique, name: BB.Process.registry_name(robot)})
      {:ok, robot: robot}
    end

    defp start_live_controller(robot, reply) do
      start_supervised!({ReplyStub, {self(), reply, BB.Process.via(robot, @controller_name)}})
    end

    test "asks the controller to turn the outputs off itself", %{robot: robot} do
      start_live_controller(robot, :ok)
      reject(Circuits.I2C, :open, 1)

      assert :ok =
               Controller.disarm(
                 robot: robot,
                 name: @controller_name,
                 bus: "i2c-1",
                 address: 0x40,
                 oe_pin: nil
               )

      assert_received {:called, :disarm}
    end

    test "falls back to the hardware when the controller reports a failure", %{robot: robot} do
      start_live_controller(
        robot,
        {:error, %BusError{bus: "i2c-1", address: 0x40, operation: :write, reason: :i2c_nak}}
      )

      expect(Circuits.I2C, :open, fn "i2c-1" -> {:ok, :bus} end)
      expect(Circuits.I2C, :write, fn :bus, 0x40, <<0xFD, 0x10>> -> :ok end)
      expect(Circuits.I2C, :close, fn :bus -> :ok end)

      assert :ok =
               Controller.disarm(
                 robot: robot,
                 name: @controller_name,
                 bus: "i2c-1",
                 address: 0x40,
                 oe_pin: nil
               )
    end
  end

  describe "handle_call :disarm" do
    setup do
      stub_pca9685_success()
      reject(Circuits.I2C, :open, 1)
      :ok
    end

    test "turns every channel fully off through the device" do
      {:ok, state} = Controller.init(default_opts())
      device = state.device

      expect(PCA9685.Device, :all_off, fn ^device -> :ok end)
      reject(PCA9685.Device, :output_disable, 1)

      assert {:reply, :ok, _state} = Controller.handle_call(:disarm, self(), state)
    end

    test "reports a write the chip doesn't acknowledge as a bus error" do
      {:ok, state} = Controller.init(default_opts())
      expect(PCA9685.Device, :all_off, fn _device -> {:error, :i2c_nak} end)

      assert {:reply,
              {:error,
               %BusError{bus: "i2c-1", address: 0x40, operation: :write, reason: :i2c_nak}},
              _state} = Controller.handle_call(:disarm, self(), state)
    end

    test "also drives the OE pin high through the device that holds it" do
      {:ok, state} = Controller.init(Keyword.put(default_opts(), :oe_pin, 17))
      device = state.device

      expect(PCA9685.Device, :all_off, fn ^device -> :ok end)
      expect(PCA9685.Device, :output_disable, fn ^device -> :ok end)

      assert {:reply, :ok, _state} = Controller.handle_call(:disarm, self(), state)
    end

    test "still drives the OE pin high when the write fails" do
      {:ok, state} = Controller.init(Keyword.put(default_opts(), :oe_pin, 17))
      device = state.device

      expect(PCA9685.Device, :all_off, fn ^device -> {:error, :i2c_nak} end)
      expect(PCA9685.Device, :output_disable, fn ^device -> :ok end)

      assert {:reply, {:error, %BusError{reason: :i2c_nak}}, _state} =
               Controller.handle_call(:disarm, self(), state)
    end

    test "reports an OE pin the device can't drive" do
      {:ok, state} = Controller.init(Keyword.put(default_opts(), :oe_pin, 17))
      expect(PCA9685.Device, :output_disable, fn _device -> {:error, :gpio_fault} end)

      assert {:reply,
              {:error,
               %OutputDisableFailed{controller: @controller_name, pin: 17, reason: :gpio_fault}},
              _state} = Controller.handle_call(:disarm, self(), state)
    end
  end

  describe "handle_call {:channel_off, channel}" do
    setup do
      stub_pca9685_success()
      reject(Circuits.I2C, :open, 1)
      {:ok, state} = Controller.init(default_opts())
      {:ok, state: state}
    end

    test "turns the channel fully off through the device", %{state: state} do
      device = state.device
      expect(PCA9685.Device, :channel_off, fn ^device, 3 -> :ok end)

      assert {:reply, :ok, _state} = Controller.handle_call({:channel_off, 3}, self(), state)
    end

    test "reports a write the chip doesn't acknowledge as a bus error", %{state: state} do
      expect(PCA9685.Device, :channel_off, fn _device, 3 -> {:error, :i2c_nak} end)

      assert {:reply,
              {:error,
               %BusError{bus: "i2c-1", address: 0x40, operation: :write, reason: :i2c_nak}},
              _state} = Controller.handle_call({:channel_off, 3}, self(), state)
    end
  end

  describe "handle_call :i2c_device" do
    test "returns the bus and address the controller is driving" do
      stub_pca9685_success()
      {:ok, state} = Controller.init(default_opts())

      assert {:reply, {:ok, [bus: "i2c-1", address: 0x40]}, _state} =
               Controller.handle_call(:i2c_device, self(), state)
    end
  end
end
