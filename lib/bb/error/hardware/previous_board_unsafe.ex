# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Error.Hardware.PreviousBoardUnsafe do
  @moduledoc """
  A board the PCA9685 controller moved away from couldn't be turned off, and
  shares the controller's output enable (OE) pin.

  Enabling outputs on that pin would enable the old board's too, and it is
  still driving whatever it was last told. The controller keeps outputs
  disabled while this holds, and tries the old board again each time the robot
  is armed.
  """
  use BB.Error,
    class: :hardware,
    fields: [:controller, :bus, :address, :oe_pin, :reason]

  @type t :: %__MODULE__{
          controller: atom() | nil,
          bus: String.t() | nil,
          address: non_neg_integer() | nil,
          oe_pin: non_neg_integer() | nil,
          reason: term()
        }

  defimpl BB.Error.Severity do
    def severity(_), do: :critical
  end

  def message(error) do
    "PCA9685 controller #{inspect(error.controller)} is keeping its outputs disabled: " <>
      "the board it left on #{error.bus} at address #{format_address(error.address)} " <>
      "shares OE pin #{inspect(error.oe_pin)} and could not be turned off - " <>
      format_reason(error.reason)
  end

  defp format_address(address) when is_integer(address),
    do: "0x" <> Integer.to_string(address, 16)

  defp format_address(address), do: inspect(address)

  defp format_reason(reason) when is_exception(reason), do: Exception.message(reason)
  defp format_reason(reason), do: inspect(reason)
end
