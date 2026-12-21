# Subsystem API

Use these methods after a successful `robot.init()`. Hardware names are case-sensitive. Match them to the active configuration on the Driver Station. The names below come from [RobotConstants](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/RobotConstants.java).

## Drivetrain: `robot.drive`

**Devices:** `FL`, `BL`, `FR`, `BR` (`DcMotor`). Left motors reverse, right motors run forward. All four use BRAKE at zero power.

- `drive(forward, strafe, turn)` stores three robot-relative inputs from −1 to 1. Positive means forward, right and clockwise, respectively. The last request before `robot.update()` wins.
- `update()` mixes the wheel powers and scales all four by the same divisor if any magnitude exceeds 1. A previous request persists until replaced.
- `stop()` clears the stored request and writes zero to all four motors immediately.

## Odometry: `robot.odo`

**Device:** `pinpoint` (`GoBildaPinpointDriver`). INIT sets pod offsets in millimeters, encoder resolution and directions, then resets position and IMU. Do not move the robot during the reset.

- `getXInches()` and `getYInches()` read displacement from the start frame. Positive X is forward at start; positive Y is left.
- `getHeadingDegrees()` returns heading in degrees. `getHeadingVelocityRadPerSec()` returns radians per second. Positive rotation is counterclockwise, **opposite** the positive drive-turn command.
- `update()` refreshes the pose. `stop()` does not reset it.

## Intake: `robot.intake`

**Devices:** `intake`, `transfer` (`DcMotor`).

- `on()` immediately powers both motors. Defaults are −0.8 for intake and +0.7 for transfer.
- `toggle()` switches between `on()` and `off()`. Call once per button press.
- `off()` and `stop()` set both powers to zero. `update()` reports the commanded state, not the physical ball count.

## Launcher: `robot.launcher`

**Devices:** `launcher` (`DcMotorEx`), `feeder` (`Servo`). INIT selects encoder control, sets FLOAT and closes the gate.

- `spinUp()` sends PIDF and the velocity target once and starts a timer. Calling it while spinning does not reset the timer or resend tuning changes.
- `getVelocity()` returns measured ticks per second, not RPM. `spinSeconds()` returns elapsed commanded spin time, or zero when stopped or reversing. Time alone does not measure readiness.
- `feed()` and `retractFeeder()` write the gate positions immediately (defaults 0.04 open, 0.30 closed). Neither controls the rollers.
- `reverse(power)` sets negative motor power and clears the spinning flag. `stopFlywheel()` cuts motor power but leaves the gate unchanged. `stop()` cuts power **and** closes the gate. Allow the wheel to coast down.

## Vision: `robot.vision`

**Devices:** `limelight` (`Limelight3A`), `limelightservo` (`Servo`). INIT selects pipeline 0 and starts the camera and Dashboard stream.

- `hasTarget()` requires a valid result younger than `AimConfig.MAX_STALENESS_MS` (default 150 ms). `getTx()` and `getTy()` return degrees or zero without a fresh target. Zero alone does not mean aligned.
- `hasAimTarget()` means a recognized cluster was selected. Check **both** `hasTarget()` and `hasAimTarget()` before using `getAimTx()`, `getAimTy()` or `getAimClusterName()`. The cluster selector does not itself reject stale frames.
- `update()` favors the cluster with the most tags, breaks ties by horizontal centering and smooths median angles over up to ten samples. It does not filter by alliance.
- `isHiveTipped(minId, maxId)` checks for a fresh tag in an inclusive range. It does not measure the hive angle. Java uses red scoring 30–33, red audience 34–37, blue audience 38–41 and blue scoring 42–45.
- `setServoPosition(position)` commands tilt. `setPipeline(index)` changes the camera pipeline, not the Java result parser. `Vision.stop()` is currently empty; `robot.stop()` does not explicitly stop the camera stream.

## Configuration and ownership

`RobotConstants` holds shared names, directions, offsets and auto defaults. `LauncherConfig` supplies flywheel PIDF, velocity, gate positions, feed powers, scan times and auto flower hold. `AimConfig` supplies shared targeting gains and limits. Dashboard changes to `@Config` fields do not persist across app restarts. Record verified values in source.

`flower` is a separate motor managed by `AutoBase` or the active TeleOp. `lightLeft` and `lightRight` are servo outputs managed by the active TeleOp. None is a `Robot` field. `MainTeleOpBase` has its own hardware lookups and tuning values; changing shared configuration alone will not migrate it.

[Read the subsystem implementations](https://github.com/Aedificatores8581/FtcRobotController24481/tree/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems) · [Trace the update order](architecture.md#follow-one-control-loop)
