<!--
SPDX-FileCopyrightText: 2025 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# AGENTS.md

This file provides guidance to AI coding agents when working with code in this repository.

## Project Overview

BB.Servo.PCA9685 is a Beam Bots integration library for driving RC servos via the PCA9685 16-channel PWM controller over I2C. It provides controller and actuator modules that plug into the BB robotics framework's DSL.

## Build and Test Commands

```bash
mix check --no-retry    # Run all checks (compile, test, format, credo, dialyzer, reuse)
mix test                # Run tests
mix test path/to/test.exs:42  # Run single test at line
mix format              # Format code
mix credo --strict      # Linting
```

The project uses `ex_check` - always prefer `mix check --no-retry` over running individual tools.

## Architecture

### Component Hierarchy

```
Controller (GenServer)
    |
    v wraps
PCA9685.Device (I2C communication)
    ^
    | used by
Actuator (GenServer) --publishes--> BeginMotion --> OpenLoopPositionEstimator
                                                        |
                                                        v publishes
                                                    JointState
```

### Key Modules

- **Controller** (`lib/bb/servo/pca9685/controller.ex`) - GenServer wrapping `PCA9685.Device`. Handles I2C bus connection, PWM frequency, and optional output-enable GPIO. `handle_options/2` reopens the device when a parameter changes the bus, address, PWM frequency or OE pin. Multiple actuators share one controller via channels 0-15.

- **Actuator** (`lib/bb/servo/pca9685/actuator.ex`) - GenServer that receives position commands (radians), converts to PWM pulse width based on joint limits, sends to controller, and publishes `BB.Message.Actuator.BeginMotion` messages. Accepts commands sent via:
  - `BB.Actuator.set_position/4` (published for observers, delivered by a call, returns `:ok` or `{:error, reason}`)
  - `BB.Actuator.set_position/4` with `delivery: :direct` (cast, publishes nothing, always returns `:ok`)

  Both arrive at `handle_command/2`; `BB.Actuator.Server` checks arm state and applies
  the joint's transmission before the driver sees them.

  `Command.Stop` turns the channel off (`{:channel_off, channel}`). It is not
  the safety path; `disarm/1` is. When the controller answers a position or
  stop write with a `BusError`, `handle_command/2` replies `{:error, error}`
  rather than `{:stop, ...}`, which reaches nobody: bb hands the error to a
  `:pubsub` caller, and to a `:direct` caller that set `reply_on_reject?`.

  The driver writes PWM and reads nothing back, so it declares no
  `c:BB.Actuator.capabilities/1` - the default `[]` is the honest answer, and a
  joint driven by it needs `BB.Sensor.OpenLoopPositionEstimator` for anything to
  know where it is.

- **Outputs** (`lib/bb/servo/pca9685/outputs.ex`) - Turns outputs fully off over a
  `Circuits.I2C` connection of its own, and drives the OE pin high with
  `Circuits.GPIO`. The fallback for paths with no live device to go through:
  both `disarm/1` callbacks when the controller is unreachable, and the boards
  in `unsafe_boards`.

### Safety

The controller and every actuator register with `BB.Safety`, and each
`disarm/1` has to make the hardware safe without any process alive:

- **Controller** registers `robot`, `name`, `bus`, `address` and `oe_pin`, and
  registers again whenever `handle_options/2` reopens the device. Before a
  reopen that changes the bus, address or OE pin, it sets the old board's
  full-OFF bit and drives the old OE pin high. That is best effort: a failure is
  logged and the switch goes ahead. `disarm/1` calls the live controller
  (`:disarm`, bounded at 1s), which sets the ALL_LED_OFF_H full-OFF bit with
  `PCA9685.Device.all_off/1` and drives OE high through the same device, which
  holds the pin. If the call fails, `disarm/1` makes the same I2C write from the
  registered opts and requests the OE pin itself, already high.
- **Actuator** asks the controller for its `bus` and `address` (`:i2c_device`) in
  `init/1`, and registers them with `robot`, `controller` and `channel` before the
  first pulse goes out. `disarm/1` calls the live controller
  (`{:channel_off, channel}`, which uses `PCA9685.Device.channel_off/2`) and
  falls back to setting that channel's
  LEDn_OFF_H full-OFF bit directly.
- **The OE pin is the arm gate.** With an `oe_pin`, the controller subscribes to
  `[:state_machine]` in `init/1` (before it reads `BB.Safety.armed?/1`, so no
  transition is missed), and enables outputs only while the robot is armed. It
  opens the device with `output_enabled: false` unless the robot is armed and
  `unsafe_boards` is empty, so OE is never driven low on open, enables outputs
  on a transition to `:armed`, and disables them on `:disarming`, `:disarmed`
  and `:error`. Without an `oe_pin` the option isn't passed: `false` needs a
  pin. The runtime's operational transitions (`:idle`, `:executing`) share the
  topic and are ignored. `:output_enable` is refused unless armed.
  Use only the public `BB.Safety` API here: `bb`'s safety controller is being
  reworked underneath it.
- A board left behind by a switch that couldn't be turned off and shares the
  new OE pin is kept in `unsafe_boards`. Outputs stay disabled while that list is
  non-empty, a `BB.Error.Hardware.PreviousBoardUnsafe` goes to
  `BB.Safety.report_error/3`, and every arm retries the old board.
- `:ok` means the chip acknowledged the write, and OE went high if configured.
  Anything else is a `BB.Error.Hardware.BusError` or
  `BB.Error.Hardware.OutputDisableFailed`, and the robot latches `:error`.
- While the controller is alive, every write goes through its
  `PCA9685.Device`, whose `{:error, reason}` the controller turns into a
  `BB.Error.Hardware.BusError` (`operation: :write`). `Outputs` is only for the
  paths with no live device. Never turn a channel off by writing equal ON and
  OFF counts: the datasheet says they must never match.
- **Without an OE pin, every safe state depends on the I2C bus.** Disarm, the
  old-board shutdown on a switch and the reset on open all go over I2C, so a
  faulty bus on a powered board leaves the servos on their last pulses with the
  robot in `:error`. A switch away from an unreachable board still goes ahead,
  with a warning. This is a deliberate choice for a hobbyist board, not a gap
  to close by refusing the switch. The docs recommend wiring OE, and a way to
  cut servo power, for anything that could hurt someone.
- The limits (an unreachable bus, digital servos that hold position, a released
  OE line, a stuck controller holding the OE pin) are listed in the
  controller's moduledoc. Keep that list and the code in step.

### BB Framework Integration

The library uses BB's:
- `BB.Message` for typed message payloads
- `BB.Actuator` for sending commands to actuators
- `BB.publish`/`BB.subscribe` for hierarchical PubSub by path
- `BB.Process.call` to communicate with sibling processes via the robot registry
- `Spark.Options` for configuration validation
- Joint limits from robot topology to derive servo parameters
- `BB.Sensor.OpenLoopPositionEstimator` (from BB core) for position feedback -
  required, not optional: `BB.Robot.State` is written from
  `BB.Message.Sensor.JointState` and nothing else, so without the estimator the
  joint stays at its initial configuration and BB warns at compile time

### Command Interface

Send commands using the `BB.Actuator` module:

```elixir
# Arm first — a disarmed robot refuses commands before they reach the driver
{:ok, cmd} = MyRobot.arm()
{:ok, :armed, _} = BB.Command.await(cmd)

# Either the actuator's unique name or its full path, and both deliveries
# arrive at the driver's `handle_command/2`.
:ok = BB.Actuator.set_position(MyRobot, :pan_servo, 0.5)
:ok = BB.Actuator.set_position(MyRobot, [:base, :pan, :pan_servo], 0.5)

# Fire-and-forget for time-critical control. Always returns `:ok`; with
# `reply_on_reject?: true` a refusal is sent back as
# `{:bb, :command_rejected, :pan_servo, ref, error}`.
BB.Actuator.set_position(MyRobot, :pan_servo, 0.5, delivery: :direct)

ref = make_ref()

:ok =
  BB.Actuator.set_position(MyRobot, :pan_servo, 0.5,
    delivery: :direct,
    command_id: ref,
    reply_on_reject?: true
  )
```

### Integration Pattern

`mix igniter.install bb_servo_pca9685` adds the controller and a parameter group
named after it (`--name`, default `pca9685`), and writes the bus and address
(`--bus`, `--address`) to `config/config.exs`. Documentation should start from
that output rather than a controller with literal options.

```elixir
defmodule MyRobot.Robot do
  use BB

  controllers do
    controller :pca9685,
               {BB.Servo.PCA9685.Controller,
                bus: param([:config, :pca9685, :bus]),
                address: param([:config, :pca9685, :address])}
  end

  parameters do
    group :config do
      group :pca9685 do
        param :bus, type: :string, doc: "I2C bus name (e.g. \"i2c-1\")"

        param :address, type: :integer, default: 0x40, doc: "I2C address of the PCA9685"
      end
    end
  end

  topology do
    link :base_link do
      joint :pan do
        type :revolute

        limit lower: ~u(-45 degree), upper: ~u(45 degree),
              velocity: ~u(60 degree_per_second), effort: ~u(1 newton_meter)

        actuator :pan_servo, {BB.Servo.PCA9685.Actuator, channel: 0, controller: :pca9685}

        sensor :pan_feedback,
               {BB.Sensor.OpenLoopPositionEstimator, actuator: :pan_servo}

        link :head do
        end
      end
    end
  end
end
```

### Testing

Tests use Mimic to mock `BB`, `BB.Process`, `BB.Robot`, `BB.Safety`, `PCA9685`, `PCA9685.Device`, `Circuits.I2C` and `Circuits.GPIO`. Test support modules are in `test/support/`.

The live paths (`:disarm`, `{:channel_off, channel}`, `{:pulse_width, ...}` and
the old-board shutdown in `handle_options/2`) are tested against
`PCA9685.Device` mocks, and refuse any `Circuits.I2C` call. `disarm/1` is tested
with no controller running: `TestRobot` has no registry, so the live call fails
the way it does after a crash, and the tests assert the I2C and GPIO calls that
turn the outputs off.

`actuator_refusal_test.exs` runs `PanTiltRobot` for real, with Mimic in global
mode and `PCA9685.Device` failing writes, to check what a `BB.Actuator` caller
hears and that the actuator is still running afterwards.

## Dependencies

- `bb` - The Beam Bots robotics framework
- `pca9685` - Low-level PCA9685 PWM controller driver
- `circuits_i2c`, `circuits_gpio` - Used directly by the disarm path (see Safety)

### Message Flow

```
BB.Actuator.set_position()
    |
    v
Actuator receives Command.Position
    |
    v
Actuator calls Controller with pulse width
    |
    v
Controller writes to PCA9685 via I2C
    |
    v
Actuator publishes BeginMotion
    |
    v
OpenLoopPositionEstimator interpolates position
    |
    v
Sensor publishes JointState
```

## Licensing headers

Every source file must carry an SPDX header — a `#`-style comment for code, an
HTML comment for Markdown, or a `<file>.license` sidecar for files that can't
hold comments (binaries, JSON, lockfiles). `mix check` runs `reuse lint` and
fails the build if one is missing.

When you create a new file, its `SPDX-FileCopyrightText` line must credit **the
user you are working for** — not you (the agent), and not this repo's original
author. Take their name from `git config user.name` (add their `user.email` if
you include one) and use the current year. Match the neighbouring files'
`SPDX-License-Identifier` (usually `Apache-2.0`):

```
SPDX-FileCopyrightText: <current year> <your user's name>

SPDX-License-Identifier: Apache-2.0
```

Never copy an existing file's copyright line onto a new file — that credits the
wrong person. When you only edit an existing file, leave its headers unchanged.
