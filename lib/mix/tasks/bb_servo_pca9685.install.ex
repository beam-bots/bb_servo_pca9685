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
    (`[:config, :pca9685]` by default). The address defaults to `0x40` in the
    robot module. The bus is written to `config/config.exs` as a startup
    parameter for the robot.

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
    ```

    ## Options

    * `--robot` - The robot module (defaults to `{AppPrefix}.Robot`).
    * `--name` - The controller name (default `pca9685`). Run the installer again
      with another name to add a second board.
    * `--bus` - The I2C bus name (default `i2c-1`).
    """

    use Igniter.Mix.Task

    alias Igniter.Project.Formatter

    @default_bus "i2c-1"

    @impl Igniter.Mix.Task
    def info(_argv, _parent) do
      %Igniter.Mix.Task.Info{
        schema: [
          robot: :string,
          name: :string,
          bus: :string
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

      igniter
      |> Formatter.import_dep(:bb_servo_pca9685)
      |> BB.Igniter.add_controller(robot_module, name, controller_code(name))
      |> BB.Igniter.add_param_group(robot_module, [:config, name], param_group_body())
      |> BB.Igniter.set_robot_param_default(robot_module, [:config, name, :bus], bus)
      |> Igniter.add_notice(topology_snippet(name))
    end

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
