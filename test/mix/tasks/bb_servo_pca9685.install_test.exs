# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule Mix.Tasks.BbServoPca9685.InstallTest do
  use ExUnit.Case
  import ExUnit.CaptureIO
  import Igniter.Test

  @moduletag :igniter

  defp project_with_robot do
    test_project()
    |> Igniter.compose_task("bb.install")
    |> apply_igniter!()
  end

  describe "controller" do
    test "uses param refs for bus and address" do
      project_with_robot()
      |> Igniter.compose_task("bb_servo_pca9685.install")
      |> assert_has_patch("lib/test/robot.ex", """
      + |    controller :pca9685,
      + |               {BB.Servo.PCA9685.Controller,
      + |                bus: param([:config, :pca9685, :bus]),
      + |                address: param([:config, :pca9685, :address])}
      """)
    end

    test "uses a custom controller name when --name is given" do
      project_with_robot()
      |> Igniter.compose_task("bb_servo_pca9685.install", ["--name", "pwm"])
      |> assert_has_patch("lib/test/robot.ex", """
      + |    controller :pwm,
      """)
    end

    test "gives a second board its own param group" do
      project_with_robot()
      |> Igniter.compose_task("bb_servo_pca9685.install")
      |> apply_igniter!()
      |> Igniter.compose_task("bb_servo_pca9685.install", ["--name", "pca9685_b"])
      |> assert_has_patch("lib/test/robot.ex", """
      + |    controller :pca9685_b,
      + |               {BB.Servo.PCA9685.Controller,
      + |                bus: param([:config, :pca9685_b, :bus]),
      + |                address: param([:config, :pca9685_b, :address])}
      """)
    end
  end

  describe "parameters group" do
    test "adds a :config.:pca9685 param group with bus and address" do
      project_with_robot()
      |> Igniter.compose_task("bb_servo_pca9685.install")
      |> assert_has_patch("lib/test/robot.ex", """
      + |    group :config do
      + |      group :pca9685 do
      + |        param :bus, type: :string, doc: "I2C bus name (e.g. \\"i2c-1\\")"
      """)
    end
  end

  describe "application config" do
    test "writes the bus default to config/config.exs" do
      project_with_robot()
      |> Igniter.compose_task("bb_servo_pca9685.install")
      |> assert_creates("config/config.exs", """
      import Config
      config :test, Test.Robot, params: [config: [pca9685: [bus: "i2c-1", address: 0x40]]]
      """)
    end

    test "honours a custom --bus option" do
      project_with_robot()
      |> Igniter.compose_task("bb_servo_pca9685.install", ["--bus", "i2c-2"])
      |> assert_creates("config/config.exs", """
      import Config
      config :test, Test.Robot, params: [config: [pca9685: [bus: "i2c-2", address: 0x40]]]
      """)
    end

    test "writes a hexadecimal --address option" do
      project_with_robot()
      |> Igniter.compose_task("bb_servo_pca9685.install", ["--address", "0x41"])
      |> assert_creates("config/config.exs", """
      import Config
      config :test, Test.Robot, params: [config: [pca9685: [bus: "i2c-1", address: 0x41]]]
      """)
    end

    test "accepts a decimal --address option" do
      project_with_robot()
      |> Igniter.compose_task("bb_servo_pca9685.install", ["--address", "65"])
      |> assert_creates("config/config.exs", """
      import Config
      config :test, Test.Robot, params: [config: [pca9685: [bus: "i2c-1", address: 0x41]]]
      """)
    end

    test "gives a second board its own address" do
      project_with_robot()
      |> Igniter.compose_task("bb_servo_pca9685.install")
      |> apply_igniter!()
      |> Igniter.compose_task("bb_servo_pca9685.install", [
        "--name",
        "pca9685_b",
        "--address",
        "0x41"
      ])
      |> assert_has_patch("config/config.exs", """
      + |    config: [pca9685: [bus: "i2c-1", address: 0x40], pca9685_b: [bus: "i2c-1", address: 0x41]]
      """)
    end

    for address <- ["0x3F", "0x80", "63", "128"] do
      test "rejects --address #{address}, which is outside the PCA9685's range" do
        project_with_robot()
        |> Igniter.compose_task("bb_servo_pca9685.install", ["--address", unquote(address)])
        |> assert_has_issue(&String.contains?(&1, "0x40 to 0x7F"))
      end
    end

    for address <- ["forty", "0x", "0x4G", "64.0"] do
      test "rejects --address #{address}, which is not a number" do
        project_with_robot()
        |> Igniter.compose_task("bb_servo_pca9685.install", ["--address", unquote(address)])
        |> assert_has_issue(&String.contains?(&1, "--address"))
      end
    end

    test "leaves the robot's robot_opts/0 child opts untouched" do
      project_with_robot()
      |> Igniter.compose_task("bb_servo_pca9685.install")
      |> assert_unchanged("lib/test/application.ex")
    end
  end

  describe "formatter" do
    test "imports bb_servo_pca9685 into .formatter.exs" do
      project_with_robot()
      |> Igniter.compose_task("bb_servo_pca9685.install")
      |> assert_has_patch(".formatter.exs", """
      + |  import_deps: [:bb_servo_pca9685, :bb]
      """)
    end
  end

  describe "notice" do
    test "prints a topology snippet for the user to paste" do
      project_with_robot()
      |> Igniter.compose_task("bb_servo_pca9685.install")
      |> assert_has_notice(&String.contains?(&1, "BB.Servo.PCA9685.Actuator"))
    end
  end

  describe "generated robot" do
    test "compiles without warnings with the printed joint added" do
      igniter =
        project_with_robot()
        |> Igniter.compose_task("bb_servo_pca9685.install", ["--address", "0x41"])

      %{notices: [notice]} = igniter

      robot_source =
        igniter.rewrite
        |> Rewrite.source!("lib/test/robot.ex")
        |> Rewrite.Source.get(:content)
        |> String.replace("defmodule Test.Robot do", "defmodule #{unique_robot_module()} do")
        |> String.replace(
          "link :base_link do\n",
          "link :base_link do\n#{notice_example(notice)}\n"
        )

      warnings = capture_io(:stderr, fn -> Code.eval_string(robot_source) end)

      assert warnings == ""
    end
  end

  describe "idempotency" do
    test "running twice produces no further changes" do
      project_with_robot()
      |> Igniter.compose_task("bb_servo_pca9685.install")
      |> apply_igniter!()
      |> Igniter.compose_task("bb_servo_pca9685.install")
      |> assert_unchanged()
    end
  end

  defp notice_example(notice) do
    notice
    |> String.split("\n")
    |> Enum.drop_while(&(not String.starts_with?(&1, "    ")))
    |> Enum.take_while(&(&1 == "" or String.starts_with?(&1, "    ")))
    |> Enum.join("\n")
  end

  defp unique_robot_module, do: "InstallTestRobot#{System.unique_integer([:positive])}"
end
