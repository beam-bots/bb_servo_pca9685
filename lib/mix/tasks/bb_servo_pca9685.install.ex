# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

if Code.ensure_loaded?(Igniter) do
  defmodule Mix.Tasks.BbServoPca9685.Install do
    @shortdoc "Installs BB.Servo.PCA9685 into a robot"
    @moduledoc """
    #{@shortdoc}

    Adds a `BB.Servo.PCA9685.Controller` to your robot module, with its `bus`
    and `address` taken from a parameter group named after the controller
    (`[:config, :pca9685]` by default). The bus and address are written to
    `config/config.exs` as startup parameters for the robot.

    The robot reads that configuration when your application starts it with
    `Application.get_env/3`. A robot created by `bb.install` already does this
    through its `robot_opts/0` helper. If your application module starts the
    robot with literal options instead, the installer replaces them with that
    call.

    Actuator and sensor entries belong on individual joints and are not added
    automatically — a snippet is printed for you to copy.

    ## Example

    ```bash
    mix igniter.install bb_servo_pca9685
    mix igniter.install bb_servo_pca9685 --bus i2c-2
    mix igniter.install bb_servo_pca9685 --name pca9685_b --address 0x41
    ```

    ## Options

    * `--robot` - The robot module (defaults to `{AppPrefix}.Robot`).
    * `--name` - The controller name (default `pca9685`). Run the installer again
      with another name to add a second board.
    * `--bus` - The I2C bus name (default `i2c-1`).
    * `--address` - The board's I2C address, in hexadecimal (`0x41`) or decimal
      (`65`). A PCA9685's address jumpers select one in `0x40` to `0x7F`
      (default `0x40`, no jumpers set).
    """

    use Igniter.Mix.Task

    alias Igniter.Project.Formatter

    @addresses 0x40..0x7F
    @default_address "0x40"
    @default_bus "i2c-1"

    @impl Igniter.Mix.Task
    def info(_argv, _parent) do
      %Igniter.Mix.Task.Info{
        schema: [
          robot: :string,
          name: :string,
          bus: :string,
          address: :string
        ],
        aliases: [r: :robot, n: :name]
      }
    end

    @impl Igniter.Mix.Task
    def igniter(igniter) do
      options = igniter.args.options
      robot_module = BB.Igniter.robot_module(igniter)
      name = options |> Keyword.get(:name, "pca9685") |> String.to_atom()
      bus = Keyword.get(options, :bus, @default_bus)

      case options |> Keyword.get(:address, @default_address) |> parse_address() do
        {:ok, address} ->
          igniter
          |> Formatter.import_dep(:bb_servo_pca9685)
          |> BB.Igniter.add_controller(robot_module, name, controller_code(name))
          |> BB.Igniter.add_param_group(robot_module, [:config, name], param_group_body())
          |> BB.Igniter.set_robot_param_default(robot_module, [:config, name, :bus], bus)
          |> BB.Igniter.set_robot_param_default(
            robot_module,
            [:config, name, :address],
            {:code, Sourceror.parse_string!(hex(address))}
          )
          |> Igniter.add_notice(topology_snippet(name))

        {:error, message} ->
          Igniter.add_issue(igniter, message)
      end
    end

    defp parse_address(argument) do
      with {:ok, address} <- parse_integer(argument) do
        if address in @addresses do
          {:ok, address}
        else
          {:error,
           "--address #{argument} is outside the PCA9685's range of " <>
             "#{hex(@addresses.first)} to #{hex(@addresses.last)}."}
        end
      end
    end

    defp parse_integer(argument) do
      {digits, base} =
        case argument do
          "0x" <> hex_digits -> {hex_digits, 16}
          "0X" <> hex_digits -> {hex_digits, 16}
          decimal_digits -> {decimal_digits, 10}
        end

      case Integer.parse(digits, base) do
        {address, ""} when address >= 0 ->
          {:ok, address}

        _ ->
          {:error,
           "--address #{argument} is not an I2C address. " <>
             "Give it in hexadecimal (0x41) or decimal (65)."}
      end
    end

    defp hex(address), do: "0x" <> Integer.to_string(address, 16)

    defp controller_code(name) do
      """
      controller :#{name}, {BB.Servo.PCA9685.Controller,
        bus: param([:config, :#{name}, :bus]),
        address: param([:config, :#{name}, :address])}
      """
    end

    defp param_group_body do
      """
      param :bus, type: :string, doc: "I2C bus name (e.g. \\"i2c-1\\")"

      param :address,
        type: :integer,
        default: 0x40,
        doc: "I2C address of the PCA9685"
      """
    end

    defp topology_snippet(controller_name) do
      """
      bb_servo_pca9685: add actuators/sensors to your joints. Example:

          joint :shoulder do
            type :revolute

            limit lower: ~u(-45 degree),
                  upper: ~u(45 degree),
                  effort: ~u(1 newton_meter),
                  velocity: ~u(60 degree_per_second)

            actuator :shoulder_servo,
                     {BB.Servo.PCA9685.Actuator, channel: 0, controller: :#{controller_name}}

            sensor :shoulder_feedback,
                   {BB.Sensor.OpenLoopPositionEstimator, actuator: :shoulder_servo}

            link :upper_arm do
            end
          end

      Component names are unique robot-wide, so give each joint's servo and
      estimator their own names.

      The estimator is part of the wiring, not an extra: `BB.Robot.State` is
      written from `BB.Message.Sensor.JointState` messages and from nothing else,
      and an RC servo reports nothing back, so a joint without one reads as
      parked at its initial position however far the servo travels.
      """
    end
  end
else
  defmodule Mix.Tasks.BbServoPca9685.Install do
    @shortdoc "Installs BB.Servo.PCA9685 into a robot"
    @moduledoc false
    use Mix.Task

    def run(_argv) do
      Mix.shell().error("""
      The bb_servo_pca9685.install task requires igniter.

          mix igniter.install bb_servo_pca9685
      """)

      exit({:shutdown, 1})
    end
  end
end
