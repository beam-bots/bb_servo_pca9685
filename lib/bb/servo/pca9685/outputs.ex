# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Servo.PCA9685.Outputs do
  @moduledoc false

  # Turns PCA9685 outputs off over a connection of its own, for the safety
  # paths that have no live process to go through: `disarm/1` when the
  # controller is dead or stuck, and boards a parameter change left behind,
  # whose device has already been released. A live controller turns outputs off
  # through its `PCA9685.Device` instead.
  #
  # Never turn a channel off by writing LEDn_ON == LEDn_OFF - the datasheet
  # says the two "should never be programmed with the same values".
  #
  # Registers and bits are from the NXP PCA9685 datasheet, Rev. 4, section 7.3.
  # Bit 4 of LEDn_OFF_H forces the output fully off and takes precedence over
  # full ON; writing it to ALL_LED_OFF_H is the datasheet's "fastest" orderly
  # shutdown. With MODE2's OCH bit clear - the power-on default, and what
  # `PCA9685.Device` configures - a single-byte write takes effect on the I2C
  # STOP, whether or not auto-increment is enabled.

  alias BB.Error.Hardware.BusError
  alias BB.Error.Hardware.OutputDisableFailed
  alias Circuits.GPIO
  alias Circuits.I2C

  @led0_off_h 0x09
  @all_led_off_h 0xFD
  @full_off 0x10

  @doc "Force every channel on the chip fully off."
  @spec turn_off_all(String.t(), 0..127) :: :ok | {:error, Exception.t()}
  def turn_off_all(bus, address), do: write(bus, address, <<@all_led_off_h, @full_off>>)

  @doc "Force one channel fully off."
  @spec turn_off_channel(String.t(), 0..127, 0..15) :: :ok | {:error, Exception.t()}
  def turn_off_channel(bus, address, channel),
    do: write(bus, address, <<@led0_off_h + 4 * channel, @full_off>>)

  @doc """
  Drive the active-low OE pin high, disabling every output.

  The line is requested already high, so it is never driven low on the way.
  """
  @spec disable(non_neg_integer(), atom()) :: :ok | {:error, OutputDisableFailed.t()}
  def disable(oe_pin, controller) do
    case GPIO.open(oe_pin, :output, initial_value: 1) do
      {:ok, gpio} ->
        GPIO.close(gpio)

      {:error, reason} ->
        {:error, %OutputDisableFailed{controller: controller, pin: oe_pin, reason: reason}}
    end
  end

  defp write(bus_name, address, data) do
    case I2C.open(bus_name) do
      {:ok, bus} ->
        try do
          case I2C.write(bus, address, data) do
            :ok -> :ok
            {:error, reason} -> {:error, bus_error(bus_name, address, :write, reason)}
          end
        after
          I2C.close(bus)
        end

      {:error, reason} ->
        {:error, bus_error(bus_name, address, :open, reason)}
    end
  end

  defp bus_error(bus, address, operation, reason),
    do: %BusError{bus: bus, address: address, operation: operation, reason: reason}
end
