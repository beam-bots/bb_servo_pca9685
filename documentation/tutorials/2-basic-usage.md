<!--
SPDX-FileCopyrightText: 2025 James Harton

SPDX-License-Identifier: Apache-2.0
-->

# Basic Usage

This tutorial shows you how to add servo-controlled joints to the robot the
installer set up, and how to configure the PCA9685 controller.

## Prerequisites

- Completed [Getting Started](1-getting-started.md), including the installer
- PCA9685 connected via I2C
- At least one servo connected to channel 0

## Adding a Servo Joint

The installer added a `:pca9685` controller and its parameter group to
`MyRobot.Robot`. Add a joint inside `link :base_link`, in the shape of the
example the installer printed:

```elixir
defmodule MyRobot.Robot do
  use BB

  commands do
    command :arm do
      handler BB.Command.Arm
      allowed_states [:disarmed]
    end

    command :disarm do
      handler BB.Command.Disarm
      allowed_states [:idle]
    end
  end

  topology do
    link :base_link do
      joint :pan do
        type :revolute

        limit lower: ~u(-90 degree),
              upper: ~u(90 degree),
              effort: ~u(1 newton_meter),
              velocity: ~u(60 degree_per_second)

        actuator :pan_servo, {BB.Servo.PCA9685.Actuator, channel: 0, controller: :pca9685}

        sensor :pan_feedback,
               {BB.Sensor.OpenLoopPositionEstimator, actuator: :pan_servo}

        link :head do
        end
      end
    end
  end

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
end
```

Four sections do the work. `controllers` holds robot-level components — one
entry per physical PCA9685 board. `parameters` holds the board's bus and
address. `topology` describes the physical structure as a tree of links and
joints, with each servo attached as an `actuator` inside its joint. `commands`
declares the arm and disarm commands; a robot starts `:disarmed` and won't move
until armed, so a robot without them can't be commanded at all.

Every joint needs a child link, even an empty one like `:head`. A joint without
one fails to compile.

The `sensor` entry is the one part that isn't about hardware. An RC servo
reports nothing back, and `BB.Robot.State` is written from
`BB.Message.Sensor.JointState` messages and from nothing else, so without
`BB.Sensor.OpenLoopPositionEstimator` the joint reads as stuck at its initial
position no matter how much the servo moves. BB warns at compile time about a
joint nothing reports on.
[Position Feedback](3-position-feedback.md) covers how the estimate is produced.

Component names must be unique across the whole robot — BB registers every
process under its name. That's why the actuator is `:pan_servo` rather than
`:servo`: the moment you add a second joint, a second `:servo` fails to compile.

## Understanding the Configuration

### Controller Options

The controller manages the I2C connection to the PCA9685. It accepts:

- `bus` - The I2C bus device name (usually `"i2c-1"` on Raspberry Pi). Required.
- `address` - The I2C address of the PCA9685 (`0x40` for a board with no
  address jumpers set). Required.
- `pwm_freq` - PWM frequency in Hz. Defaults to 50, which is standard for
  servos.
- `oe_pin` - GPIO pin connected to the PCA9685's OE (Output Enable) pin.
  Optional.

The installer's controller takes `bus` and `address` from parameters, so you
can change them without editing the robot module. The other options take plain
values. Add them to the controller entry:

```elixir
    controller :pca9685,
               {BB.Servo.PCA9685.Controller,
                bus: param([:config, :pca9685, :bus]),
                address: param([:config, :pca9685, :address]),
                oe_pin: 25}
```

### Changing the Bus or Address

`bus` and `address` are parameters in the `[:config, :pca9685]` group. A
parameter takes its value from, in order:

1. its `default` in the robot module
2. a parameter store, if you use one
3. the robot's startup params

The address has a default of `0x40`. The bus has no default. The installer wrote
both to `config/config.exs` as startup params, and your application passes that
configuration to the robot when it starts it.

To change either setting for every start, edit `config/config.exs`. For a board
at `0x41` on `i2c-1`:

```elixir
import Config
config :my_robot, MyRobot.Robot, params: [config: [pca9685: [bus: "i2c-1", address: 0x41]]]
```

You can also change them while the robot is running:

```elixir
iex> BB.Parameter.set(MyRobot.Robot, [:config, :pca9685, :address], 0x41)
:ok
```

The controller closes the board and opens the one at the new address.
Opening a PCA9685 resets it, so every servo on it stops receiving pulses until
you next command it. If nothing answers at the new address, the controller
stops, just as it would if it failed to start.

A value set at runtime lasts until the robot restarts, unless you use a
parameter store. See BB's [Parameters](https://hexdocs.pm/bb/07-parameters.html)
tutorial for how parameters work.

### Joint Limits

The `limit` entity defines the physical constraints of your joint:

- `effort` - Maximum force or torque (**required**)
- `velocity` - Maximum rotation speed (**required**, used for timing calculations)
- `lower` - Minimum position (maps to servo's minimum pulse)
- `upper` - Maximum position (maps to servo's maximum pulse)
- `acceleration` - Maximum acceleration; when omitted, motion timing assumes a
  rectangular velocity profile

These values are used by the actuator to:
1. Map positions to PWM pulse widths
2. Clamp commanded positions to safe values
3. Calculate expected movement duration

An RC servo won't report or obey a torque limit, but `effort` is required on
every joint, so give it a figure from the servo's datasheet.

### Actuator Options

The actuator controls a single servo channel:

```elixir
actuator :pan_servo, {BB.Servo.PCA9685.Actuator,
  channel: 0,          # Required: PCA9685 channel (0-15)
  controller: :pca9685, # Required: name of the controller
  min_pulse: 500,      # Optional: minimum pulse width in µs (default: 500)
  max_pulse: 2500      # Optional: maximum pulse width in µs (default: 2500)
}
```

Most servos work well with the defaults. Adjust `min_pulse` and `max_pulse` if
your servo has different endpoints.

## Starting the Robot

The BB installer added the robot to your application's supervision tree, so
starting the application starts the robot:

```bash
iex -S mix
```

The robot opens the PCA9685 when it starts. On a machine without the board,
the application fails to start. To try the robot without any hardware attached,
start it in simulation:

```bash
SIMULATE=1 iex -S mix
```

Controllers default to `simulation: :omit`, so the real PCA9685 controller does
not start and no I2C traffic happens. Actuators are swapped for
`BB.Sim.Actuator`, and the open-loop position estimator from
[Position Feedback](3-position-feedback.md) works unchanged.

## Arming the Robot

A robot starts `:disarmed` and will not move. Arming is a command, not a flag —
run it and wait for the result:

```elixir
iex> {:ok, command} = MyRobot.Robot.arm()
{:ok, #PID<0.234.0>}

iex> BB.Command.await(command)
{:ok, :armed, [next_state: :idle]}
```

Each command you declare in the `commands` section becomes a function on the
robot module. Disarming works the same way. It stops every servo's pulse train,
and pulls the PCA9685's OE pin high if you've wired one:

```elixir
iex> {:ok, command} = MyRobot.Robot.disarm()
iex> BB.Command.await(command)
{:ok, :disarmed, [next_state: :disarmed]}
```

Drive safety state through these commands rather than calling `BB.Safety`
directly — going through the command system is what runs a robot's prearm
checks.

## Commanding the Servo

With the robot armed, send position commands by actuator name.
`set_position/4` publishes the command for observers, waits for the actuator to
take it, and answers `:ok` or `{:error, reason}` — so a refusal is something you
find out about rather than assume away:

```elixir
# Move to centre (0 degrees)
:ok = BB.Actuator.set_position(MyRobot.Robot, :pan_servo, 0.0)

# Move to -45 degrees (in radians)
case BB.Actuator.set_position(MyRobot.Robot, :pan_servo, -0.785) do
  :ok -> :moving
  {:error, reason} -> Logger.error(Exception.message(reason))
end

# Using the unit sigil for degrees
import BB.Unit
:ok = BB.Actuator.set_position(MyRobot.Robot, :pan_servo, BB.Robot.Units.to_radians(~u(-45 degree)))
```

> **Note:** The DSL takes `~u` sigil values, but the runtime command functions
> take plain numbers in SI base units — radians here. Convert with
> `BB.Robot.Units.to_radians/1`.

For a control path that can't afford the round trip, `delivery: :direct` casts
to the actuator and publishes nothing. It always returns `:ok`; pass
`reply_on_reject?: true` to be sent `{:bb, :command_rejected, ...}` if the
actuator refuses it:

```elixir
BB.Actuator.set_position(MyRobot.Robot, :pan_servo, -0.785, delivery: :direct)

ref = make_ref()

:ok =
  BB.Actuator.set_position(MyRobot.Robot, :pan_servo, -0.785,
    delivery: :direct,
    command_id: ref,
    reply_on_reject?: true
  )
```

You command joints in **joint-space**. BB applies the joint's transmission and
hands this driver motor-space values, so the driver never does joint-to-motor
maths.

Both take either the actuator's unique name or its full path through the
topology (`[:base_link, :pan, :pan_servo]` here), and both arrive at the
driver's `handle_command/2` — which delivery you chose isn't something the
driver can see.

## Position Clamping

The actuator automatically clamps positions to the joint limits:

```elixir
# Joint limits are -90° to +90°
# This command will be clamped to +90° (π/2 radians)
BB.Actuator.set_position(MyRobot.Robot, :pan_servo, 3.14)  # Requested: 180°, actual: 90°
```

## Reversing Direction

If your servo rotates in the opposite direction to the joint, reverse the
actuator's joint transmission:

```elixir
actuator :pan_servo, {BB.Servo.PCA9685.Actuator,
  channel: 0,
  controller: :pca9685
} do
  transmission do
    reversed? true
  end
end
```

The driver continues to map motor-space limits to PWM pulse widths; the
transmission reverses the mapping between joint space and motor space.

## Example: Pan-Tilt Head

To build a pan-tilt mechanism with two servos, replace the `topology` section of
`MyRobot.Robot` with this one. The `controllers`, `parameters` and `commands`
sections stay as they are.

```elixir
  topology do
    link :base_link do
      joint :pan do
        type :revolute

        limit lower: ~u(-90 degree),
              upper: ~u(90 degree),
              effort: ~u(1 newton_meter),
              velocity: ~u(90 degree_per_second)

        actuator :pan_servo, {BB.Servo.PCA9685.Actuator, channel: 0, controller: :pca9685}

        sensor :pan_feedback,
               {BB.Sensor.OpenLoopPositionEstimator, actuator: :pan_servo}

        link :pan_platform do
          joint :tilt do
            type :revolute

            limit lower: ~u(-45 degree),
                  upper: ~u(45 degree),
                  effort: ~u(1 newton_meter),
                  velocity: ~u(60 degree_per_second)

            actuator :tilt_servo, {BB.Servo.PCA9685.Actuator, channel: 1, controller: :pca9685}

            sensor :tilt_feedback,
                   {BB.Sensor.OpenLoopPositionEstimator, actuator: :tilt_servo}

            link :camera_mount do
            end
          end
        end
      end
    end
  end
```

Note that each servo and estimator has its own name. Naming both `:servo` is the
most common way to get a compile error here — names are global, not scoped to
their joint.

Command both servos:

```elixir
{:ok, command} = MyRobot.Robot.arm()
{:ok, :armed, _} = BB.Command.await(command)

# Look left and up
:ok = BB.Actuator.set_position(MyRobot.Robot, :pan_servo, -0.785)   # -45°
:ok = BB.Actuator.set_position(MyRobot.Robot, :tilt_servo, 0.524)   # +30°
```

## Example: Hexapod Leg (6 Servos)

The PCA9685's 16 channels make it ideal for multi-servo robots. This `topology`
section drives one leg from channels 0 to 2:

```elixir
  topology do
    link :base_link do
      # Leg 1
      joint :leg1_coxa do
        type :revolute

        limit lower: ~u(-45 degree),
              upper: ~u(45 degree),
              effort: ~u(1 newton_meter),
              velocity: ~u(90 degree_per_second)

        actuator :leg1_coxa_servo, {BB.Servo.PCA9685.Actuator, channel: 0, controller: :pca9685}

        sensor :leg1_coxa_feedback,
               {BB.Sensor.OpenLoopPositionEstimator, actuator: :leg1_coxa_servo}

        link :leg1_coxa_link do
          joint :leg1_femur do
            type :revolute

            limit lower: ~u(-90 degree),
                  upper: ~u(30 degree),
                  effort: ~u(1 newton_meter),
                  velocity: ~u(90 degree_per_second)

            actuator :leg1_femur_servo,
                     {BB.Servo.PCA9685.Actuator, channel: 1, controller: :pca9685}

            sensor :leg1_femur_feedback,
                   {BB.Sensor.OpenLoopPositionEstimator, actuator: :leg1_femur_servo}

            link :leg1_femur_link do
              joint :leg1_tibia do
                type :revolute

                limit lower: ~u(-120 degree),
                      upper: ~u(0 degree),
                      effort: ~u(1 newton_meter),
                      velocity: ~u(90 degree_per_second)

                actuator :leg1_tibia_servo,
                         {BB.Servo.PCA9685.Actuator, channel: 2, controller: :pca9685}

                sensor :leg1_tibia_feedback,
                       {BB.Sensor.OpenLoopPositionEstimator, actuator: :leg1_tibia_servo}

                link :leg1_foot do
                end
              end
            end
          end
        end
      end

      # Leg 2 uses channels 3, 4, 5
      # Leg 3 uses channels 6, 7, 8
      # ... and so on
    end
  end
```

With sixteen channels to name, a `<leg>_<segment>_servo` convention keeps every
actuator name unique without much thought.

## Multiple PCA9685 Boards

For robots with more than 16 servos, add a second board. First set an address
jumper on it so the two boards have different addresses (see
[Getting Started](1-getting-started.md#multiple-pca9685-boards)). Then run the
installer again with a different controller name and the new board's address.
With the A0 jumper set, that's `0x41`:

```bash
mix igniter.install bb_servo_pca9685 --name pca9685_b --address 0x41
```

This adds a second controller, with its own parameter group named after it:

```elixir
  controllers do
    controller :pca9685,
               {BB.Servo.PCA9685.Controller,
                bus: param([:config, :pca9685, :bus]),
                address: param([:config, :pca9685, :address])}

    controller :pca9685_b,
               {BB.Servo.PCA9685.Controller,
                bus: param([:config, :pca9685_b, :bus]),
                address: param([:config, :pca9685_b, :address])}
  end

  parameters do
    group :config do
      group :pca9685 do
        param :bus, type: :string, doc: "I2C bus name (e.g. \"i2c-1\")"

        param :address, type: :integer, default: 0x40, doc: "I2C address of the PCA9685"
      end

      group :pca9685_b do
        param :bus, type: :string, doc: "I2C bus name (e.g. \"i2c-1\")"

        param :address, type: :integer, default: 0x40, doc: "I2C address of the PCA9685"
      end
    end
  end
```

And it writes the new board's bus and address to `config/config.exs` alongside
the first board's:

```elixir
config :my_robot, MyRobot.Robot,
  params: [
    config: [pca9685: [bus: "i2c-1", address: 0x40], pca9685_b: [bus: "i2c-1", address: 0x41]]
  ]
```

The `controller:` option picks which board drives each servo:

```elixir
  topology do
    link :base_link do
      # First 16 servos use :pca9685
      joint :joint_0 do
        type :revolute

        limit lower: ~u(-90 degree),
              upper: ~u(90 degree),
              effort: ~u(1 newton_meter),
              velocity: ~u(60 degree_per_second)

        actuator :servo_0, {BB.Servo.PCA9685.Actuator, channel: 0, controller: :pca9685}
        sensor :servo_0_feedback, {BB.Sensor.OpenLoopPositionEstimator, actuator: :servo_0}

        link :link_0 do
        end
      end

      # Servos 17+ use :pca9685_b
      joint :joint_16 do
        type :revolute

        limit lower: ~u(-90 degree),
              upper: ~u(90 degree),
              effort: ~u(1 newton_meter),
              velocity: ~u(60 degree_per_second)

        actuator :servo_16, {BB.Servo.PCA9685.Actuator, channel: 0, controller: :pca9685_b}
        sensor :servo_16_feedback, {BB.Sensor.OpenLoopPositionEstimator, actuator: :servo_16}

        link :link_16 do
        end
      end
    end
  end
```

Both actuators sit on channel 0 — of different boards. It's the `controller:`
option that picks the board, and the component names that must differ.

## Output Enable Control

If you've connected the PCA9685's OE pin to a GPIO, add `oe_pin` to the
controller:

```elixir
    controller :pca9685,
               {BB.Servo.PCA9685.Controller,
                bus: param([:config, :pca9685, :bus]),
                address: param([:config, :pca9685, :address]),
                oe_pin: 25}
```

With an OE pin wired, it becomes the hardware arm gate: the outputs are
enabled only while the robot is armed. The controller turns them on when you
arm and off when you disarm, so the servos stay limp from start-up until the
first arm, even though each actuator sends its initial position.

While the robot is armed you can also control the outputs by hand:

```elixir
# Disable all servo outputs (servos go limp)
BB.Process.call(MyRobot.Robot, :pca9685, :output_disable)

# Re-enable outputs - refused with BB.Error.State.NotArmed unless the robot is armed
BB.Process.call(MyRobot.Robot, :pca9685, :output_enable)
```

Without an `oe_pin` configured, both calls return
`{:error, %BB.Error.Hardware.NoOutputEnablePin{}}`.

This is useful for:
- Emergency stops
- Allowing manual positioning of servos
- Reducing power consumption when idle

Disarming pulls OE high for you, and a clean controller shutdown does the same
in the device's `terminate/2`. Disarming also sets the chip's full-OFF bit on
every channel, so it stops the servos with or without an OE pin, and with or
without a live controller process: if the controller has crashed, the disarm
opens the I2C bus itself. If the board can't be reached, the robot enters
`:error`.

## Next Steps

To get position feedback from your servos, see [Position Feedback](3-position-feedback.md).
