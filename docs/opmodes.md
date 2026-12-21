# Competition OpModes

Select the **registered name** on the Driver Station. `@TeleOp` and `@Autonomous` specify the name and group. `@Disabled` hides an entry even if the file compiles. A folder called `tests` does not prevent a program from running.

## Main TeleOp Red and Blue

For the full control loop and launch checks, see [Blue TeleOp](blue-teleop.md).

`Main TeleOp Red` and `Main TeleOp Blue` (group `Main`) share both gamepads' controls through [MainTeleOpBase](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOpBase.java). Each overrides `getAlliance()` to select the appropriate targets.

!!! warning "Before START"
    The active TeleOp initializes the feeder to 0.04 and the flywheel toggle starts on. Expect the wheel to spin at START. This differs from the [practice TeleOp](teleop-migration.md).

### Gamepad 1

- **Left stick:** forward/back and strafe. **Right stick X:** turn, with a default manual multiplier of 0.8.
- **X:** toggle the flywheel. **Right bumper:** toggle intake and transfer. **Left bumper:** reverse the intake roller without reversing transfer.
- **Left trigger ≥ 0.3:** open the feeder manually. D-pad up/down offsets that loop's servo request by ±0.01.
- **Right trigger ≥ 0.5:** request automatic aim. With an accepted target, the controller replaces forward and turn inputs but keeps manual strafe. Alignment and wheel speed can trigger automatic feeding.

### Gamepad 2

- **A / B:** command positive / negative flower power while held. Releasing both requests zero.
- **Right trigger ≥ 0.7:** reverse the intake. **Left bumper:** override flywheel velocity with reverse power.

When comparing controls, follow the entire loop. `launcherAndIntake()` runs before `drive()` calculates auto-aim. The gate reads the previous `AUTOLAUNCH` flag. Some invalid-target returns occur before that flag is cleared. `updateLEDS()` can also reverse intake at a count of four. Test loss of target, trigger release, simultaneous buttons and STOP without game pieces.

## Preserve the aiming contract

The two aiming implementations are not interchangeable.

- **Main TeleOp:** Limelight pipeline 3 returns Python output. Java checks freshness, reads target status from `[0]`, yaw from `[1]`, cluster from `[3]` and distance in meters from `[5]`. It converts distance to inches and filters clusters by alliance.
- **Shared subsystems:** `Vision` starts on pipeline 0 and reads fiducials. `AimController.calculate(txDegrees, tyDegrees, turnRateRadPerS)` uses angles and odometry turn rate, not distance in inches. Read `forward()` and `turn()` after calculating. `isAimed()` checks small output powers, not target freshness, alliance or flywheel speed.

Before moving aim, verify the deployed script with the camera operator. `doc/PythonSnapScript.py` and `limelight/PythonSnapScript.py` use different `_fit()` tuple elements in the fallback calculation. The scripts also label the blue tag ranges differently from `RobotConstants`. Compare Java's `updatePythonInputs()` array against the script's `llrobot` indices before relying on HUD indicators.

## Competition autonomous

For the shot decision and all three Blue parking routes, see [Blue autonomous](blue-auto.md).

The six [competition routines](https://github.com/Aedificatores8581/FtcRobotController24481/tree/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto) extend `AutoBase`. Each starts the launcher before scanning. A matching tag leads to `shoot()`; a scan timeout stops the flywheel and the route continues without shooting.

- `RedAudience` and `BlueScoring`: default 8-second scan and the longer route with heading targets 89°, 4° and 70°.
- `RedScoring` and `BlueAudience`: default 10-second scan, 24 inches forward, turn to −90°, drive 41 inches and back away.
- `RedScoringStars` and `BlueAudienceStars`: default 10-second scan, 24 inches forward and a short reverse. `RedScoringStars` waits another 0.3 seconds after detection before shooting.

### Write a route

Create a new class in `opmodes/auto/`. Extend `AutoBase`, give it a unique `@Autonomous` name and override `runRoutine()`. Keep the inherited `runOpMode()` so initialization, start delay, telemetry and cleanup stay in one place.

- `driveInches(inches, power)` measures straight-line displacement from the current position. Use a **positive distance** and negative power to reverse.
- `turnToDegrees(targetDegrees, power)` takes an absolute heading, not a relative turn. Pass a positive power magnitude. The helper chooses direction by comparing headings; it doesn't wrap across ±180°.
- `driveSeconds(seconds, power)` drives for elapsed time. Movement helpers stop and pause for `AUTO_PAUSE_MS` (250 ms by default).
- `waitSeconds(seconds)` continues subsystem updates while waiting. `scanForTip(minId, maxId)` also accepts a third argument for timeout in seconds.
- `shoot()` waits for 5 seconds of total spin time by default, including scan time. It feeds for 4 seconds, then stops the flywheel, closes the gate and stops intake. It does not check measured velocity.
- `brakeFlower()` applies BRAKE and the configured hold power (default −0.15) if the motor exists. `AutoBase` maintains that command during `tick()` and removes power on exit.

!!! warning "No movement timeout"
    Distance and heading helpers can keep driving if Pinpoint stops changing. The match timer is reported, not a per-step watchdog. Check the pose first, allow clearance and press STOP immediately if motion and telemetry disagree.

## Bench tests

Read the selected test's `runOpMode()` before INIT. `Launcher Parity Test` can feed balls. `Flywheel Stability Test` runs the wheel until stopped. `Odom Auto - 2 Flowers` drives the robot. Tests may map hardware directly or use their own settings. A passing test does not establish that the competition OpMode uses the same code.
