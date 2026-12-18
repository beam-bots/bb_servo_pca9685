# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Servo.PCA9685.ActuatorRefusalTest do
  @moduledoc """
  A command whose write the chip doesn't acknowledge, sent through
  `BB.Actuator` to a running `PanTiltRobot`, so what is under test is what the
  caller hears and whether the actuator survives - not just the callback's
  return value, which `BB.Servo.PCA9685.ActuatorTest` covers.
  """
  use ExUnit.Case, async: false
  use Mimic

  import ExUnit.CaptureLog

  alias BB.Error.Hardware.BusError

  setup :set_mimic_global
  setup :verify_on_exit!

  # The initial pulse at `init/1` is the centre of the default 500-2500µs
  # range, so every other pulse is a commanded position.
  @initial_pulse 1500

  setup do
    stub(PCA9685, :acquire, fn _opts -> {:ok, self()} end)
    stub(PCA9685, :release, fn _device -> :ok end)
    stub(PCA9685.Device, :all_off, fn _device -> :ok end)
    stub(PCA9685.Device, :channel_off, fn _device, _channel -> {:error, :i2c_nak} end)

    stub(PCA9685.Device, :pulse_width, fn
      _device, _channel, @initial_pulse -> :ok
      _device, _channel, _pulse -> {:error, :i2c_nak}
    end)

    # Stopping the robot disarms it, and the actuators' live `channel_off`
    # fails above, so `disarm/1` falls back to the bus directly.
    stub(Circuits.I2C, :open, fn _bus -> {:ok, :bus} end)
    stub(Circuits.I2C, :write, fn :bus, _address, _data -> :ok end)
    stub(Circuits.I2C, :close, fn :bus -> :ok end)

    start_supervised!(PanTiltRobot)

    {:ok, command} = PanTiltRobot.arm()
    {:ok, :armed, _} = BB.Command.await(command)

    actuator = BB.Process.whereis(PanTiltRobot, :pan_servo)
    {:ok, actuator: actuator, monitor: Process.monitor(actuator)}
  end

  describe "a stop whose channel can't be turned off" do
    test "is refused to a `:pubsub` caller", context do
      with_log(fn ->
        assert {:error, %BusError{reason: :i2c_nak}} =
                 BB.Actuator.stop(PanTiltRobot, :pan_servo, delivery: :pubsub)
      end)

      assert_still_running(context)
    end

    test "is refused to a `:direct` caller that asked to hear", context do
      ref = make_ref()

      with_log(fn ->
        :ok =
          BB.Actuator.stop(PanTiltRobot, :pan_servo,
            delivery: :direct,
            command_id: ref,
            reply_on_reject?: true
          )

        assert_receive {:bb, :command_rejected, :pan_servo, ^ref, %BusError{reason: :i2c_nak}}
      end)

      assert_still_running(context)
    end
  end

  describe "a position whose pulse width can't be written" do
    test "is refused to a `:pubsub` caller", context do
      with_log(fn ->
        assert {:error, %BusError{reason: :i2c_nak}} =
                 BB.Actuator.set_position(PanTiltRobot, :pan_servo, 0.5)
      end)

      assert_still_running(context)
    end

    test "is refused to a `:direct` caller that asked to hear", context do
      ref = make_ref()

      with_log(fn ->
        :ok =
          BB.Actuator.set_position(PanTiltRobot, :pan_servo, 0.5,
            delivery: :direct,
            command_id: ref,
            reply_on_reject?: true
          )

        assert_receive {:bb, :command_rejected, :pan_servo, ^ref, %BusError{reason: :i2c_nak}}
      end)

      assert_still_running(context)
    end
  end

  # The synchronous call can only return once the actuator has handled every
  # command ahead of it, so a crash would already have delivered `:DOWN`.
  defp assert_still_running(%{actuator: actuator, monitor: monitor}) do
    :sys.get_state(actuator)
    refute_received {:DOWN, ^monitor, :process, ^actuator, _reason}
  end
end
