# Robot and subsystem objects

`Robot` is the Java object that groups the team's shared mechanisms and sensors for one OpMode run. It is not the physical robot or a program you select on the Driver Station. The OpMode decides **what to do**. Each subsystem knows **how to operate its devices**.

Follow one OpMode from setup to a button press: the named fields and the array point to the same five objects.

```text
OpMode starts
  └─ robot = new Robot(hardwareMap, telemetry)
       ├─ Creates five subsystem objects
       │  drive · odo · launcher · intake · vision
       └─ Stores references in Subsystem[]
          [drive, odo, launcher, intake, vision]
                     │
                     ▼
OpMode calls robot.init() once
                     │
                     ▼
Each pass through the OpMode loop
  ├─ Use a named field to command one subsystem
  │  Right bumper pressed → robot.intake.toggle()
  └─ Call robot.update() to walk the array
     Each initialized subsystem gets update()
```

This chapter explains the design. Students maintain current buttons, tag choices and routes in [Current competition OpModes](opmodes.md) each week.

For example, a driver presses the right bumper. The TeleOp detects the press and calls `robot.intake.toggle()`. `Intake` decides whether to switch both motors on or off. The TeleOp never needs to know their port names or power signs.

## Choose the right Java relationship

- **`extends` shares behavior.** `RedAudience extends AutoBase`, and `AutoBase extends LinearOpMode`. The SDK calls the inherited `runOpMode()`. `AutoBase` handles setup and cleanup, then delegates the route to the child's `protected void runRoutine()`. Override `runRoutine()`, not the entire lifecycle.
- **`implements` defines a contract.** `Intake implements Subsystem`, so it provides `init()`, `update()` and `stop()`. Its extra commands, such as `toggle()`, belong to `Intake`, not to every subsystem.
- **A field gives one object access to another.** An OpMode creates one `Robot`. `Robot` holds a `public final Intake intake` and four other subsystem references. `final` prevents replacing the object; calling its methods can still change its state.

`MainTeleOpRed` and `MainTeleOpBlue` inherit their shared loop from `MainTeleOpBase` and override `getAlliance()`. This lets both alliances share [driver controls](teleop.md#driver-controls) while selecting different aiming targets.

## What `new Robot(...)` creates

In the [practice TeleOp](teleop-migration.md), `Robot robot = new Robot(hardwareMap, telemetry);` creates an object and stores a reference to it in a local variable. In [AutoBase](base-opmodes.md), the reference goes into a `protected` field so the route and inherited helper methods can all use it.

1. The SDK provides a `hardwareMap` for finding configured devices and a telemetry destination. Pass the original pair to `Robot` once per run, outside the loop.
2. The constructor creates one `MultipleTelemetry` and passes it and the hardware map to five new objects: `Drivetrain`, `Odometry`, `Launcher`, `Intake` and `Vision`.
3. The constructor stores each reference twice: once in a named field and once in a private array. It also allocates a parallel `boolean[]` named `initOk`. Each entry starts as `false`.
4. `robot.init()` asks those objects to look up their devices and configure them. Creating an `Intake` and finding the two motors are separate operations.

## Two references, one intake

These lines come from the `Robot` constructor:

```java
drive    = new Drivetrain(hardwareMap, telemetry);
odo      = new Odometry(hardwareMap, telemetry);
launcher = new Launcher(hardwareMap, telemetry);
intake   = new Intake(hardwareMap, telemetry);
vision   = new Vision(hardwareMap, telemetry);
// Logging omitted.
subsystems = new Subsystem[] {drive, odo, launcher, intake, vision};
initOk = new boolean[subsystems.length];
```

The array holds references, not copies. Inside `Robot`, `intake` and `subsystems[3]` point to the same object. The declared type determines which methods Java lets you call:

- `robot.intake` has type `Intake`. An OpMode can call `toggle()` on it. The object remembers its private `running` flag after the method returns.
- `subsystems[3]` has type `Subsystem`. The loop can call `update()` without knowing about rollers. Java runs `Intake.update()` on that same object, which reports the `running` flag.

This is **composition**: `Robot` has an intake. A route inherits access to `robot` from `AutoBase`; it does not inherit motor objects or extend `Intake`. `Subsystem` supplies method signatures, not shared motor state.

The entire contract fits in three methods. There is no `toggle()` here because a camera and a drivetrain do not need an intake command.

```java
public interface Subsystem {
    void init();
    void update();
    void stop();
}
```

The objects stay reachable through `robot` across loop iterations. Creating them again inside the loop would reset state such as the launcher timer and discard the previous initialization results. After a run, objects with no remaining references become eligible for Java garbage collection. That does not switch off hardware. [Call `stop()` explicitly](lifecycle.md#stop-release-the-outputs).

## Follow one control loop

Read [Init, update and stop](lifecycle.md) for a pass through all five objects, including when motor writes happen and how the Driver Station receives the result.

## Add a subsystem

For a new mechanism such as a lift:

1. Add hardware names to `RobotConstants`. Put adjustable values in a [configuration class](configuration.md), not in button handling.
2. Create `subsystems/Lift.java` implementing `Subsystem`. Store `HardwareMap` and `Telemetry` in its constructor. Map hardware and select a safe initial state in `init()`.
3. Expose commands that describe the mechanism, such as `raise()` and `hold()`. Keep motor references private. Never read a gamepad or wait in `update()`.
4. Implement `stop()` to make the mechanism safe. Test it even if START never occurs.
5. In `Robot`, add a typed field, construct it with the shared telemetry, and include it in `subsystems` **before** `initOk` is allocated. Otherwise `Robot` won't call its lifecycle methods.
6. Exercise one command at a time in a practice OpMode. Remove the old hardware mapping when moving ownership.

Use `control/` for decisions that need numbers but no hardware. `AimController` is an example. `PIDController.calculate()` currently returns zero, and `MathUtil.angleWrap()` returns its input; neither is a working controller or wrap implementation.

**Source:** [Robot](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java) · [Subsystem interface](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Subsystem.java) · [AutoBase](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto/AutoBase.java)
