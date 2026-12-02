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

  ## Safety

  This controller implements the `BB.Controller` behaviour. When the robot is disarmed
  or crashes, the OE pin is pulled high to disable all servo outputs. If no OE pin
  is configured, the disarm callback returns `:ok` (individual actuators handle
  their own channel disarm).

  Both the I2C bus handle and the OE GPIO live inside the wrapped device process, so
  `disarm/1` can only reach the hardware while the controller process is alive. If the
  controller has crashed or is wedged, the disarm call fails and returns
  `{:error, reason}`, driving the robot into the `:error` state rather than falsely
  reporting success. For a hardware-independent kill that survives a dead controller,
  wire an `:oe_pin`: a clean controller shutdown pulls it high via the device's
  `terminate/2`.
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

  alias BB.Error.Hardware.NoOutputEnablePin

  @doc """
  Disable all servo outputs by pulling the OE pin high.

  Called by `BB.Safety.Controller` when the robot is disarmed or crashes.
  If no OE pin is configured, returns :ok (individual actuators handle their channels).

  Note: This callback calls through the Controller GenServer, so it only works
  if the Controller process is still alive. If the call cannot be delivered the
  hardware cannot be made safe, so `{:error, reason}` is returned (driving the
  robot into the `:error` state) rather than a false `:ok`.
  """
  @impl BB.Controller
  def disarm(opts) do
    name = Keyword.fetch!(opts, :name)

    try do
      case GenServer.call(name, :output_disable) do
        :ok -> :ok
        {:error, %NoOutputEnablePin{}} -> :ok
        {:error, reason} -> {:error, reason}
      end
    catch
      :exit, reason -> {:error, {:exit, reason}}
    end
  end

  @impl BB.Controller
  def init(opts) do
    bb = Keyword.fetch!(opts, :bb)
    device_opts = device_opts(opts)

    case PCA9685.acquire(device_opts) do
      {:ok, device} ->
        state = %{
          bb: bb,
          device: device,
          device_opts: device_opts,
          oe_pin: opts[:oe_pin],
          name: bb.name
        }

        BB.Safety.register(__MODULE__,
          robot: state.bb.robot,
          path: state.bb.path,
          opts: [name: state.name]
        )

        {:ok, state}

      {:error, reason} ->
        {:stop, reason}
    end
  end

  @doc """
  Reopen the PCA9685 when a parameter changes the bus, address, PWM frequency or
  OE pin.

  Opening the device initialises the chip, so every channel stops pulsing until
  its actuator is next commanded. If the new device can't be opened the
  controller stops.
  """
  @impl BB.Controller
  def handle_options(new_opts, %{device_opts: device_opts} = state) do
    case device_opts(new_opts) do
      ^device_opts -> {:ok, state}
      new_device_opts -> reopen_device(new_device_opts, new_opts[:oe_pin], state)
    end
  end

  defp reopen_device(device_opts, oe_pin, state) do
    PCA9685.release(state.device)

    case PCA9685.acquire(device_opts) do
      {:ok, device} ->
        {:ok, %{state | device: device, device_opts: device_opts, oe_pin: oe_pin}}

      {:error, reason} ->
        {:stop, reason}
    end
  end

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
    result = PCA9685.Device.pulse_width(state.device, channel, microseconds)
    {:reply, result, state}
  end

  def handle_call(:output_enable, _from, %{oe_pin: nil, name: name} = state) do
    {:reply, {:error, %NoOutputEnablePin{controller: name}}, state}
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

  @impl BB.Controller
  def terminate(_reason, state) do
    # A failed reopen in `handle_options/2` stops the controller with the
    # device it has already released still in its state.
    if Process.alive?(state.device), do: PCA9685.release(state.device)
    :ok
  end
end
