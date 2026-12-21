# Troubleshooting

If a mechanism moves unexpectedly, press **STOP** before diagnosing it. First record the selected OpMode, alliance and active hardware configuration. A setting in `MainTeleOpBase` may differ from a similarly named setting in `LauncherConfig`.

## Gradle fails before Java compilation

Open the folder containing `settings.gradle`. Verify that Android Studio finished syncing and installed the SDK components requested by Gradle. Use the project's Gradle wrapper. For a first build, disable offline mode. Fix the first failing dependency or compiler error before addressing later errors.

## An OpMode is missing

1. Check the registered `name` in `@TeleOp` or `@Autonomous`, not just the file name.
2. Check for `@Disabled`, an abstract class, a duplicate registration name or a file outside the TeamCode source set. Don't enable a deprecated program to fix a missing practice program.
3. Confirm the **TeamCode** app was installed on the paired Control Hub. Building an APK alone does not update the robot.

## INIT reports skipped hardware

Press STOP. Read the subsystem name and first initialization exception in the log. Match the [device names and types](subsystems.md) against the active configuration. For example, `Intake` requires both `intake` and `transfer`. Correct the configuration, then run INIT again. A successful app launch does not mean every subsystem is ready.

## Wheels keep moving or do not respond

Check the `Drive` telemetry line. When the sticks are centered, all three commands should be zero. Submit the current values every loop, including zeros. `robot.drive.drive()` stores them; `robot.update()` writes the motors. Remove any second code path that writes the same motors.

If a distance or turn step does not finish, stop the run. With motors inactive, check that Pinpoint X increases forward, Y increases left and heading increases counterclockwise. Verify offsets in millimeters, pod type and encoder directions. Don't compensate for a reversed sensor by increasing motor power.

## Intake toggles repeatedly or runs backward

Use `gamepad1.rightBumperWasPressed()` for one toggle per press. Check both motors individually with the robot unloaded. The old standalone intake and the shared intake use opposite power signs. In the active TeleOp, eject and ball-count logic can override the toggle.

## The launcher runs but does not shoot

Keep the robot unloaded. Compare measured and requested **ticks per second**. Check the gate and transfer separately. `spinUp()` does not open the feeder, and `feed()` does not run the intake. If you changed shared PIDF or target speed, stop the wheel and start it again to send the new request.

## Aim is missing or points at the wrong hive

Check camera tilt, selected pipeline, tag IDs, result age and alliance. A zero offset without a fresh valid target is not a lock. Compare the [two aiming contracts](opmodes.md#preserve-the-aiming-contract). If the target disappears, verify that the gate closes and manual control returns before testing with game pieces.
