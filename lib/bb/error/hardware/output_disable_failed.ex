# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Error.Hardware.OutputDisableFailed do
  @moduledoc """
  The PCA9685's output enable (OE) pin could not be driven high.

  Returned by `BB.Servo.PCA9685.Controller.disarm/1` when an OE pin is
  configured but could not be driven high to disable every output.
  """
  use BB.Error,
    class: :hardware,
    fields: [:controller, :pin, :reason]

  @type t :: %__MODULE__{
          controller: atom() | nil,
          pin: non_neg_integer() | nil,
          reason: term()
        }

  defimpl BB.Error.Severity do
    def severity(_), do: :error
  end

  def message(%{controller: controller, pin: pin, reason: reason}) do
    "Could not drive output enable pin #{inspect(pin)} high on PCA9685 controller " <>
      "#{inspect(controller)}: #{inspect(reason)}"
  end
end
