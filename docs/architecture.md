# Robot and inheritance

The OpMode decides **what to do**. A subsystem knows **how to operate a device**. `Robot` creates and calls the subsystems in a fixed order.

For example, a driver presses the right bumper. The TeleOp detects the press and calls `robot.intake.toggle()`. `Intake` decides whether to switch both motors on or off. The TeleOp never needs to know their port names or power signs.

## Choose the right Java relationship

- **`extends` shares behavior.** `RedAudience extends AutoBase`, and `AutoBase extends LinearOpMode`. The SDK calls the inherited `runOpMode()`. `AutoBase` handles setup and cleanup, then delegates the route to the child's `protected void runRoutine()`. Override `runRoutine()`, not the entire lifecycle.
- **`implements` defines a contract.** `Intake implements Subsystem`, so it provides `init()`, `update()` and `stop()`. Its extra commands, such as `toggle()`, belong to `Intake`, not to every subsystem.
- **A field gives one object access to another.** An OpMode creates one `Robot`. `Robot` holds a `public final Intake intake` and four other subsystem references. `final` prevents replacing the object; calling its methods can still change its state.

`MainTeleOpRed` and `MainTeleOpBlue` inherit their shared loop from `MainTeleOpBase` and override `getAlliance()`. That base still maps devices directly. Inheriting from it does **not** give you `robot.drive`. Use the [migration tutorial](teleop-migration.md) for a separate practice implementation.

## Follow one control loop

1. **Construct.** Pass the SDK's original `hardwareMap` and `telemetry` to `new Robot(hardwareMap, telemetry)`. The constructor creates shared telemetry for the Driver Station and Dashboard, then constructs the subsystem objects.
2. **Initialize.** Call `robot.init()` once before START. It tries each subsystem separately and logs success or a warning. Keep the robot still for the Pinpoint reset.
3. **Decide.** Read controls and the most recent sensor values. Resolve competing requests, then send one final request per mechanism. Send a zero drive request when the driver releases the sticks.
4. **Update.** Add your telemetry to `robot.telemetry` and call `robot.update()` once. It calls initialized subsystems in order: `drive`, `odo`, `launcher`, `intake`, `vision`. It then sends the combined telemetry.
5. **Stop.** In a `LinearOpMode`, put `robot.stop()` in `finally`. In an iterative `OpMode`, call it from `stop()`. Clean up devices outside `Robot` separately.

`drive.drive()` stores a request for the next update. `intake.on()` writes motor power immediately. Pinpoint and camera readings refresh during the update, so a decision made before it uses the previous sample. Don't add another full update just to flush telemetry.

!!! warning "A skipped subsystem still has a Java object"
    `Robot` uses a private `initOk` array to skip failed subsystems in `update()` and `stop()`. It does not guard calls such as `robot.intake.on()`. A non-null `robot.intake` does not prove both motors were found. Stop at INIT and correct the configuration.

## Add a subsystem

For a new mechanism such as a lift:

1. Add hardware names to `RobotConstants`. Put adjustable values in a configuration class, not in button handling.
2. Create `subsystems/Lift.java` implementing `Subsystem`. Store `HardwareMap` and `Telemetry` in its constructor. Map hardware and select a safe initial state in `init()`.
3. Expose commands that describe the mechanism, such as `raise()` and `hold()`. Keep motor references private. Never read a gamepad or wait in `update()`.
4. Implement `stop()` to make the mechanism safe. Test it even if START never occurs.
5. In `Robot`, add a typed field, construct it with the shared telemetry, and include it in `subsystems` **before** `initOk` is allocated. Otherwise `Robot` won't call its lifecycle methods.
6. Exercise one command at a time in a practice OpMode. Remove the old hardware mapping when moving ownership.

Use `control/` for decisions that need numbers but no hardware. `AimController` is an example. `PIDController.calculate()` currently returns zero, and `MathUtil.angleWrap()` returns its input; neither is a working controller or wrap implementation.

**Source:** [Robot](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Robot.java) · [Subsystem interface](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/Subsystem.java) · [AutoBase](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto/AutoBase.java)
