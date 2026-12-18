# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Servo.PCA9685.ActuatorTest do
  use ExUnit.Case, async: true
  use Mimic

  setup :verify_on_exit!

  alias BB.Actuator.MotorProfile
  alias BB.Error.Hardware.BusError
  alias BB.Error.Invalid.JointConfig, as: JointConfigError
  alias BB.Message
  alias BB.Message.Actuator.Command
  alias BB.Servo.PCA9685.Actuator

  @joint_name :test_joint
  @actuator_name :test_servo
  @controller_name :test_pca9685
  @i2c_device [bus: "i2c-1", address: 0x40]

  defp position_command(position, opts \\ []) do
    message_opts =
      [position: position * 1.0]
      |> maybe_add_opt(:command_id, opts[:command_id])

    Message.new!(Command.Position, @joint_name, message_opts)
  end

  defp maybe_add_opt(opts, _key, nil), do: opts
  defp maybe_add_opt(opts, key, value), do: Keyword.put(opts, key, value)

  defp default_bb_context do
    %{robot: TestRobot, path: [@joint_name, @actuator_name]}
  end

  defp motor_profile(overrides \\ []) do
    base = %MotorProfile{
      motor_lower: -0.5,
      motor_upper: 0.5,
      motor_velocity_limit: 1.0,
      motor_initial_position: 0.0
    }

    struct!(base, overrides)
  end

  defp stub_controller_success do
    stub(BB.Process, :call, fn _robot, _name, _msg, _timeout -> :ok end)

    stub(BB.Process, :call, fn
      _robot, _name, :i2c_device -> {:ok, @i2c_device}
      _robot, _name, _msg -> :ok
    end)

    stub(BB.Safety, :register, fn _module, _opts -> :ok end)
    stub(BB.Actuator, :publish_begin_motion, fn _robot, _path, _opts -> :ok end)
  end

  describe "init/1" do
    test "succeeds with a complete motor profile" do
      stub_controller_success()

      opts = [
        bb: default_bb_context(),
        channel: 0,
        controller: @controller_name,
        motor_profile: motor_profile()
      ]

      assert {:ok, state} = Actuator.init(opts)

      assert state.motor_profile.motor_lower == -0.5
      assert state.motor_profile.motor_upper == 0.5
      assert state.motor_profile.motor_velocity_limit == 1.0
      assert state.motor_range == 1.0
    end

    test "stores channel and controller name" do
      stub_controller_success()

      opts = [
        bb: default_bb_context(),
        channel: 5,
        controller: @controller_name,
        motor_profile: motor_profile()
      ]

      assert {:ok, state} = Actuator.init(opts)
      assert state.channel == 5
      assert state.controller == @controller_name
    end

    test "fails when motor profile has no lower limit" do
      opts = [
        bb: default_bb_context(),
        channel: 0,
        controller: @controller_name,
        motor_profile: motor_profile(motor_lower: nil)
      ]

      assert {:stop, %JointConfigError{joint: @joint_name, field: :lower}} = Actuator.init(opts)
    end

    test "fails when motor profile has no upper limit" do
      opts = [
        bb: default_bb_context(),
        channel: 0,
        controller: @controller_name,
        motor_profile: motor_profile(motor_upper: nil)
      ]

      assert {:stop, %JointConfigError{joint: @joint_name, field: :upper}} = Actuator.init(opts)
    end

    test "fails when motor profile has no velocity limit" do
      opts = [
        bb: default_bb_context(),
        channel: 0,
        controller: @controller_name,
        motor_profile: motor_profile(motor_velocity_limit: nil)
      ]

      assert {:stop, %JointConfigError{joint: @joint_name, field: :velocity}} =
               Actuator.init(opts)
    end

    test "initialises servo at center position" do
      stub_controller_success()

      opts = [
        bb: default_bb_context(),
        channel: 0,
        controller: @controller_name,
        motor_profile: motor_profile(motor_lower: -1.0, motor_upper: 1.0)
      ]

      assert {:ok, state} = Actuator.init(opts)

      assert state.current_motor_angle == 0.0
      assert state.current_pulse == 1500.0
    end

    test "sends initial pulse to controller" do
      test_pid = self()

      stub(BB.Process, :call, fn
        TestRobot, @controller_name, :i2c_device ->
          {:ok, @i2c_device}

        TestRobot, @controller_name, {:pulse_width, 3, 1500} ->
          send(test_pid, :initial_pulse_sent)
          :ok
      end)

      stub(BB.Safety, :register, fn _module, _opts -> :ok end)

      opts = [
        bb: default_bb_context(),
        channel: 3,
        controller: @controller_name,
        motor_profile: motor_profile(motor_lower: -1.0, motor_upper: 1.0)
      ]

      {:ok, _state} = Actuator.init(opts)

      assert_receive :initial_pulse_sent
    end

    test "stops with the controller's error when the initial pulse can't be written" do
      error = %BusError{bus: "i2c-1", address: 0x40, operation: :write, reason: :i2c_nak}

      stub(BB.Process, :call, fn
        TestRobot, @controller_name, :i2c_device -> {:ok, @i2c_device}
        TestRobot, @controller_name, {:pulse_width, 3, _pulse} -> {:error, error}
      end)

      stub(BB.Safety, :register, fn _module, _opts -> :ok end)

      opts = [
        bb: default_bb_context(),
        channel: 3,
        controller: @controller_name,
        motor_profile: motor_profile()
      ]

      assert {:stop, ^error} = Actuator.init(opts)
    end

    test "registers for disarm with the controller's bus and address, before the first pulse" do
      test_pid = self()

      stub(BB.Process, :call, fn
        TestRobot, @controller_name, :i2c_device ->
          {:ok, @i2c_device}

        TestRobot, @controller_name, {:pulse_width, 3, _pulse} ->
          send(test_pid, :initial_pulse_sent)
          :ok
      end)

      expect(BB.Safety, :register, fn Actuator, registration ->
        send(test_pid, {:registered, registration})
        :ok
      end)

      opts = [
        bb: default_bb_context(),
        channel: 3,
        controller: @controller_name,
        motor_profile: motor_profile()
      ]

      {:ok, _state} = Actuator.init(opts)

      assert_received {:registered, registration}
      assert_received :initial_pulse_sent
      assert registration[:path] == [@joint_name, @actuator_name]

      assert Enum.sort(registration[:opts]) ==
               Enum.sort(
                 robot: TestRobot,
                 controller: @controller_name,
                 channel: 3,
                 bus: "i2c-1",
                 address: 0x40
               )
    end

    test "exits without registering when the controller can't be reached" do
      stub(BB.Process, :call, fn TestRobot, @controller_name, :i2c_device ->
        exit({:noproc, {GenServer, :call, [@controller_name, :i2c_device, 5000]}})
      end)

      reject(BB.Safety, :register, 2)

      opts = [
        bb: default_bb_context(),
        channel: 3,
        controller: @controller_name,
        motor_profile: motor_profile()
      ]

      catch_exit(Actuator.init(opts))
    end

    test "uses the motor profile's initial position" do
      stub_controller_success()

      opts = [
        bb: default_bb_context(),
        channel: 0,
        controller: @controller_name,
        motor_profile: motor_profile(motor_initial_position: 1.0)
      ]

      assert {:ok, state} = Actuator.init(opts)
      assert state.current_motor_angle == 1.0
    end
  end

  describe "angle_to_pulse conversion" do
    setup do
      stub_controller_success()

      opts = [
        bb: default_bb_context(),
        channel: 0,
        controller: @controller_name,
        min_pulse: 500,
        max_pulse: 2500,
        motor_profile: motor_profile(motor_lower: -1.0, motor_upper: 1.0)
      ]

      {:ok, state} = Actuator.init(opts)

      {:ok, state: state}
    end

    test "lower limit maps to min_pulse", %{state: state} do
      test_pid = self()

      expect(BB.Process, :call, fn TestRobot, @controller_name, {:pulse_width, 0, pulse} ->
        send(test_pid, {:pulse, pulse})
        :ok
      end)

      Actuator.handle_command(position_command(-1.0), state)

      assert_receive {:pulse, 500}
    end

    test "upper limit maps to max_pulse", %{state: state} do
      test_pid = self()

      expect(BB.Process, :call, fn TestRobot, @controller_name, {:pulse_width, 0, pulse} ->
        send(test_pid, {:pulse, pulse})
        :ok
      end)

      Actuator.handle_command(position_command(1.0), state)

      assert_receive {:pulse, 2500}
    end

    test "center maps to mid_pulse", %{state: state} do
      test_pid = self()

      expect(BB.Process, :call, fn TestRobot, @controller_name, {:pulse_width, 0, pulse} ->
        send(test_pid, {:pulse, pulse})
        :ok
      end)

      Actuator.handle_command(position_command(0.0), state)

      assert_receive {:pulse, 1500}
    end
  end

  describe "stop" do
    setup do
      stub_controller_success()

      opts = [
        bb: default_bb_context(),
        channel: 0,
        controller: @controller_name,
        min_pulse: 500,
        max_pulse: 2500,
        motor_profile: motor_profile(motor_lower: -1.0, motor_upper: 1.0)
      ]

      {:ok, state} = Actuator.init(opts)

      {:ok, state: state}
    end

    test "cuts the pulse train for its own channel", %{state: state} do
      test_pid = self()

      expect(BB.Process, :call, fn TestRobot, @controller_name, {:channel_off, 0} ->
        send(test_pid, :channel_off)
        :ok
      end)

      assert {:noreply, _state} =
               Actuator.handle_command(
                 %Message{payload: %Command.Stop{}},
                 state
               )

      assert_received :channel_off
    end

    test "replies with the controller's error when the channel can't be turned off",
         %{state: state} do
      error = %BusError{bus: "i2c-1", address: 0x40, operation: :write, reason: :i2c_nak}

      expect(BB.Process, :call, fn TestRobot, @controller_name, {:channel_off, 0} ->
        {:error, error}
      end)

      {result, log} =
        ExUnit.CaptureLog.with_log(fn ->
          Actuator.handle_command(%Message{payload: %Command.Stop{}}, state)
        end)

      assert {:reply, {:error, ^error}, ^state} = result
      assert log =~ "i2c_nak"
    end
  end

  describe "position clamping" do
    setup do
      stub_controller_success()

      opts = [
        bb: default_bb_context(),
        channel: 0,
        controller: @controller_name,
        min_pulse: 500,
        max_pulse: 2500,
        motor_profile: motor_profile(motor_lower: -1.0, motor_upper: 1.0)
      ]

      {:ok, state} = Actuator.init(opts)

      {:ok, state: state}
    end

    test "clamps position below lower limit", %{state: state} do
      test_pid = self()

      expect(BB.Process, :call, fn TestRobot, @controller_name, {:pulse_width, 0, pulse} ->
        send(test_pid, {:pulse, pulse})
        :ok
      end)

      Actuator.handle_command(position_command(-5.0), state)

      assert_receive {:pulse, 500}
    end

    test "clamps position above upper limit", %{state: state} do
      test_pid = self()

      expect(BB.Process, :call, fn TestRobot, @controller_name, {:pulse_width, 0, pulse} ->
        send(test_pid, {:pulse, pulse})
        :ok
      end)

      Actuator.handle_command(position_command(5.0), state)

      assert_receive {:pulse, 2500}
    end
  end

  describe "begin_motion publishing" do
    setup do
      stub_controller_success()

      opts = [
        bb: default_bb_context(),
        channel: 0,
        controller: @controller_name,
        motor_profile: motor_profile(motor_lower: -1.0, motor_upper: 1.0)
      ]

      {:ok, state} = Actuator.init(opts)

      {:ok, state: state}
    end

    test "calls publish_begin_motion with motor-space opts", %{state: state} do
      test_pid = self()

      expect(BB.Actuator, :publish_begin_motion, fn robot, path, opts ->
        send(test_pid, {:published, robot, path, opts})
        :ok
      end)

      before = System.monotonic_time(:millisecond)
      Actuator.handle_command(position_command(0.5), state)

      assert_receive {:published, TestRobot, [@joint_name, @actuator_name], opts}

      assert opts[:initial_position] == 0.0
      assert opts[:target_position] == 0.5
      assert is_integer(opts[:expected_arrival])
      assert opts[:expected_arrival] >= before + round(0.5 / 1.0 * 1000)
    end

    test "replies with the controller's error, and publishes nothing, when the pulse can't be written",
         %{state: state} do
      error = %BusError{bus: "i2c-1", address: 0x40, operation: :write, reason: :i2c_nak}

      expect(BB.Process, :call, fn TestRobot, @controller_name, {:pulse_width, 0, _pulse} ->
        {:error, error}
      end)

      reject(BB.Actuator, :publish_begin_motion, 3)

      {result, log} =
        ExUnit.CaptureLog.with_log(fn ->
          Actuator.handle_command(position_command(0.5), state)
        end)

      assert {:reply, {:error, ^error}, ^state} = result
      assert log =~ "i2c_nak"
    end

    test "calculates expected arrival based on velocity", %{state: state} do
      test_pid = self()

      expect(BB.Actuator, :publish_begin_motion, fn _robot, _path, opts ->
        send(test_pid, {:arrival, opts[:expected_arrival], System.monotonic_time(:millisecond)})
        :ok
      end)

      before = System.monotonic_time(:millisecond)
      Actuator.handle_command(position_command(1.0), state)

      assert_receive {:arrival, expected_arrival, published_at}

      travel_time_ms = round(1.0 / 1.0 * 1000)
      assert expected_arrival >= before + travel_time_ms
      assert expected_arrival <= published_at + travel_time_ms
    end
  end

  describe "integer position handling" do
    setup do
      stub_controller_success()

      opts = [
        bb: default_bb_context(),
        channel: 0,
        controller: @controller_name,
        motor_profile: motor_profile(motor_lower: -1.0, motor_upper: 1.0)
      ]

      {:ok, state} = Actuator.init(opts)

      {:ok, state: state}
    end

    test "accepts integer position and converts to float", %{state: state} do
      test_pid = self()

      expect(BB.Process, :call, fn TestRobot, @controller_name, {:pulse_width, 0, _pulse} ->
        send(test_pid, :called)
        :ok
      end)

      assert {:noreply, new_state} = Actuator.handle_command(position_command(0), state)
      assert new_state.current_motor_angle == 0.0

      assert_receive :called
    end
  end

  describe "disarm/1" do
    # `TestRobot` has no registry, so a real `BB.Process.call/4` can't reach any
    # controller - the situation after a crash or once the robot has stopped.
    defp disarm_opts(overrides \\ []) do
      Keyword.merge(
        [robot: TestRobot, controller: @controller_name, channel: 5, bus: "i2c-1", address: 0x40],
        overrides
      )
    end

    test "with the controller gone, turns its channel fully off over a fresh I2C connection" do
      expect(Circuits.I2C, :open, fn "i2c-1" -> {:ok, :bus} end)
      # LED5_OFF_H (0x09 + 4 * 5) with the full-OFF bit set.
      expect(Circuits.I2C, :write, fn :bus, 0x40, <<0x1D, 0x10>> -> :ok end)
      expect(Circuits.I2C, :close, fn :bus -> :ok end)

      assert :ok = Actuator.disarm(disarm_opts())
    end

    test "with the controller gone, reports a bus it can't open" do
      expect(Circuits.I2C, :open, fn "i2c-1" -> {:error, :enoent} end)
      reject(Circuits.I2C, :write, 3)

      assert {:error, %BusError{bus: "i2c-1", address: 0x40, operation: :open, reason: :enoent}} =
               Actuator.disarm(disarm_opts())
    end

    test "with the controller gone, reports a write the chip doesn't acknowledge" do
      expect(Circuits.I2C, :open, fn "i2c-1" -> {:ok, :bus} end)
      expect(Circuits.I2C, :write, fn :bus, 0x40, _data -> {:error, :i2c_nak} end)
      expect(Circuits.I2C, :close, fn :bus -> :ok end)

      assert {:error, %BusError{operation: :write, reason: :i2c_nak}} =
               Actuator.disarm(disarm_opts())
    end

    test "asks a live controller to turn the channel off" do
      expect(BB.Process, :call, fn TestRobot, @controller_name, {:channel_off, 5}, _timeout ->
        :ok
      end)

      reject(Circuits.I2C, :open, 1)

      assert :ok = Actuator.disarm(disarm_opts())
    end

    test "falls back to the hardware when a live controller doesn't answer" do
      expect(BB.Process, :call, fn TestRobot, @controller_name, {:channel_off, 5}, timeout ->
        exit({:timeout, {GenServer, :call, [@controller_name, {:channel_off, 5}, timeout]}})
      end)

      expect(Circuits.I2C, :open, fn "i2c-1" -> {:ok, :bus} end)
      expect(Circuits.I2C, :write, fn :bus, 0x40, <<0x1D, 0x10>> -> :ok end)
      expect(Circuits.I2C, :close, fn :bus -> :ok end)

      assert :ok = Actuator.disarm(disarm_opts())
    end

    test "falls back to the hardware when a live controller's write fails" do
      expect(BB.Process, :call, fn TestRobot, @controller_name, {:channel_off, 5}, _timeout ->
        {:error, %BusError{bus: "i2c-1", address: 0x40, operation: :write, reason: :i2c_nak}}
      end)

      expect(Circuits.I2C, :open, fn "i2c-1" -> {:ok, :bus} end)
      expect(Circuits.I2C, :write, fn :bus, 0x40, <<0x1D, 0x10>> -> :ok end)
      expect(Circuits.I2C, :close, fn :bus -> :ok end)

      assert :ok = Actuator.disarm(disarm_opts())
    end
  end
end
