# To-do: Port both Main TeleOps to Robot

**Open student project.** Move one feature, prove both practice programs still work, then commit. Stop after any passing slice. The competition programs stay available throughout.

**Optional names:** Each “change this to” suggestion names an extracted responsibility. Use it or keep the old name. Update callers with Android Studio's **Refactor → Rename**. Never rename SDK callbacks, interface methods or overrides independently. Proposed helpers below must be implemented before calling them.

## Before the first slice: make a working copy

1. Start a [feature branch](../workflow.md). In `opmodes/teleop/`, copy [MainTeleOpBase](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOpBase.java) as `PracticeTeleOpBase`. Keep the full working loop. Its hardware and helpers are private, so a child alone cannot replace them.
2. Copy `MainTeleOpBlue` and `MainTeleOpRed` as `PracticeTeleOpBlue` and `PracticeTeleOpRed`. Extend `PracticeTeleOpBase`, keep each alliance return value, and register unique names **Practice Blue** and **Practice Red** in group **Practice**. Add `@Disabled` to both until supervised testing. Never register the abstract base.
3. Build and compare both copies against the [current controls](../opmodes.md), [Blue](../blue-teleop.md) and [Red](../red.md#main-teleop-red) guides. Record button behavior, Dashboard values and INIT positions. Commit this baseline before moving hardware.

`allianceName()` → change this to `allianceDisplayName()` for the ready message. Keep the numeric alliance separate from display text.

### Repeat after every slice

- **Build:** Run `./gradlew :TeamCode:assembleDebug` from the repository root. On Windows use `.\gradlew.bat :TeamCode:assembleDebug`. Do not install a failed build.
- **Test:** With a mentor, unload the robot, raise the wheels, clear moving parts and assign someone to STOP. Enable only the practice entry under test, [install](../build.md#install-on-the-control-hub) and confirm the selected name. The gate can move at INIT and the flywheel starts enabled at START. Test both alliances separately.
- **Regression:** Repeat a brief drive, intake toggle, camera, launcher toggle and STOP check. Exercise the new slice's checks below. Verify unchanged controls still work. Record what ran on hardware separately from what only compiled.
- **Recover:** On unexpected motion, press STOP and wait for coast-down. Compare your diff to the last passing commit. Revert only the current extraction as a unit, including its callers, and retest. Never re-enable an old motor writer alongside the new one.
- **Save:** Restore `@Disabled`, commit the passing slice and note its hash. If you cannot test, label it **build only** and leave the hardware checkpoint open.

### Keep one owner during the transition

`initRobot()` → change this to `initPracticeHardware()` while it still initializes the unmoved devices.

Keep the current combined telemetry and original loop order. Construct each migrated subsystem once in the practice base, initialize it there, call its update once per pass and stop it in `finally` if initialization succeeded. Keep cleanup for the unmoved devices too. Remove only that slice's direct hardware fields, setup and writes. **Do not call `Robot.init()` yet.** It initializes all five shared subsystems, even those still owned by the old code.

## Slice 1: Drivetrain and controls

**Move.** `drive()` → change this to `requestDriveMotion()`. Move `FL`, `BL`, `FR`, `BR`, direction setup, BRAKE, wheel mixing and power writes to the existing `subsystems/Drivetrain`. Keep joystick interpretation in the practice base.

```java
// Before: one of four direct wheel commands
FL.setPower(frontLeftPower);
```

```java
// After: field in PracticeTeleOpBase
private Drivetrain drivetrain;

// In setup, after combined telemetry is created
drivetrain = new Drivetrain(hardwareMap, telemetry);
drivetrain.init();
```

Do not remove the assisted drive path. Replace **both** places that calculate wheel sums with a choice of forward, strafe and turn. Start each pass with the manual request:

```java
double forward = -gamepad1.left_stick_y;
double strafe = gamepad1.left_stick_x;
double turn = turnspeed * gamepad1.right_stick_x;
// On an accepted aim request, substitute assisted forward and turn here.
drivetrain.drive(forward, strafe, turn);
drivetrain.update();  // temporary owner, until the final handoff
```

Capture the assisted values where the old code computes wheel powers, **before** later branches zero `axial` and `yaw`. Preserve strafe and do not multiply assisted yaw by `turnspeed`. Keep camera tilt in the base for now. Remove the old `FL.getPower()` and other smoothing reads with the wheel fields. If `DRIVESMOOTHFACTOR` is used, move the previous-power calculation into a TeleOp-only mixer first. Its default is zero.

**Verify:** Centered sticks stop all wheels. Test each axis, diagonal plus turn, then assist with strafe. The shared mixer normalizes combined inputs; compare ratios, not just top speed.

**If it breaks:** Check wheel directions, yaw sign, duplicate writes and whether you sent zeros. If assist alone fails, inspect where you captured its outputs.

## Slice 2: Limelight camera, tilt and display

**Move.** Start with camera ownership, not aiming math. In `Vision`, reuse camera startup and the 10 FPS Dashboard stream. Add a TeleOp initialization option selecting pipeline 3 **before streaming**, retaining pipeline 0 for autonomous. Use `setServoPosition(position)` during active driving to preserve live tilt at the default 0.15.

`updateLimelightHUD()` → change this to `publishDriverHud()`. Keep assembling the values in the base. Add a `Vision` method to send them so only it touches the camera.

```java
// Before, inside the base
LLResult result = limelight.getLatestResult();
// After, using a proposed accessor for the frame cached by Vision.update()
LLResult result = vision.latestFrame();
```

Use only one declaration. Call `vision.update()` just before the old aiming logic. In Python mode skip the pipeline 0 fiducial parser. Keep the original Python validation and math intact. Move both camera and Dashboard stream shutdown into `Vision.stop()`, which is currently empty.

Preserve the HUD payload order: heading, measured speed, target speed, yaw rate in degrees/s, flags, forward and sideways speed in m/s, alliance, count. Flags are 1 for aim requested, 2 for locked and 4 for connected. Compare with the deployed Python script: the checked-in scripts interpret some indices differently.

**Verify:** Check live video, tilt, target labels and HUD on both alliances. Release aim and check manual control. STOP must end streaming. Confirm an auto still selects pipeline 0.

**If it breaks:** Check the selected pipeline, frame age and Python indices separately. A working video feed does not prove the targeting data is correct.

## Slice 3: Pinpoint odometry

**Move.** `updateOdometry()` → change this to `readChassisVelocity()`. Let `Odometry` own `pinpoint`. Add `getForwardVelocityMps()` and `getSidewaysVelocityMps()` using `getVelX` and `getVelY` in millimeters per second divided by 1,000. Keep `odo.update()` at the top of the loop.

```java
angularVelocity = odo.getHeadingVelocityRadPerSec();
double headingDeg = odo.getHeadingDegrees();
```

Use radians/s for damping and convert only the HUD rate to degrees/s. The shared initializer sets offsets and directions and resets pose and IMU. The original TeleOp does not reset them. Add a TeleOp initialization option if heading must survive the transition from auto.

**Verify:** Check stationary readings, heading before and after INIT, then forward, lateral and rotation signs in a supervised movement test.

**If it breaks:** Check reset policy, unit conversion and whether Pinpoint updates before aim. Do not compensate for a bad measurement by retuning yaw.

## Slice 4: Intake and transfer

**Move.** `launcherAndIntake()` → change this to `applyMechanismRequests()` as its direct writes become subsystem commands. Keep the launch and flower code running. Give `Intake` both motors, using `DcMotorEx` for both so existing current telemetry and counting still compile. Add current and transfer-power accessors before removing old fields.

```java
// Before: the base toggles intakeActive and writes both motors.
// After: Intake remembers the normal collection state.
if (gamepad1.rightBumperWasPressed()) {
    rollers.toggle();
}
```

Add `setReverseOverride(boolean)` to `Intake`. Reverse only the intake, not transfer. On release reapply the stored collection state. Keep autonomous `on()` and `off()` immediate. Replace the intake write in the LED method too. Resolve the override after the count is updated:

```java
rollers.setReverseOverride(gamepad1.left_bumper
        || gamepad2.right_trigger >= 0.7 || ballCount == 4);
```

**Verify:** One press toggles once. Test both reverse controls with collection on and off. Transfer must retain its request. Verify default collection powers of -0.8 and +0.7 and preserve Dashboard edits.

**If it breaks:** Look for a leftover `intakeActive` flag or a later motor write. Check the full-count override before diagnosing a stuck reverse.

## Slice 5: Ball counting

**Move.** `updateBallCount()` → change this to `estimateBallCount()`. Put the calculation in `control/BallCounter`, owned by `Intake`. Keep motor reads in `Intake`. Sample after the transfer command, once per loop. Expose `rollers.getBallCount()` to the base, HUD and lights.

Freeze the count at transfer power ≤ 0.05. Seed the filter with the first valid current, then use 30% new and 70% previous. Increase at 450, 1100, 1700 and 2150 mA. Decrease below each threshold minus 50 mA. Keep both loops so one sample can cross multiple thresholds.

**Verify:** With simulated readings, a first powered sample of 2200 mA gives four. Stopping transfer freezes four. A filtered value of 2099 mA while powered drops it to three. Check that four still requests reverse.

**If it breaks:** Compare raw and filtered mA, transfer power and count. Do not feed a raw test value into an assertion about filtered current.

## Slice 6: Launcher and feeder

**Move.** Give `Launcher` both `launcher` and `feeder`. Keep the X toggle enabled by default at START. Add a TeleOp velocity command that accepts live PIDF `(35, 1, 2.5, 13)` and 1880 ticks/s. Keep autonomous `spinUp()` at its own defaults; it ignores repeated calls. Preserve the gamepad 2 left bumper override with `reverse(1.0)` and resume the toggle state on release.

```java
// Before
launcher.setVelocity(launcherActive ? vel : 0);
// After, with a proposed TeleOp-specific command
if (gamepad2.left_bumper) wheel.reverse(1.0);
else wheel.setTeleOpVelocity(launcherActive ? vel : 0, Pidf);
```

Use `wheel.getVelocity()` for aiming, HUD and telemetry. Add a gate command for manual left trigger ≥ 0.3 or the existing automatic flag. Use 0.04 open and 0.30 closed, then apply D-pad down/up by 0.01 within [0, 1] **per pass**, not cumulatively. Do not start rollers when opening the gate. Resolve the original 0.04 INIT position versus the shared 0.30 with a mentor before testing. Leave aim timing unchanged until slice 7.

**Verify:** Unloaded, check INIT, START, X, trim release, live speed changes and reverse priority with the wheel stopped before changing direction. STOP must close the gate and cut power. Allow coast-down.

**If it breaks:** Check which profile was applied and whether repeated commands are ignored. Compare measured ticks/s with the requested target, not the old RPM label.

## Slice 7: Auto aim in four checkpoints

`autoAim()` → change this to `coordinateAimAssist()`. Keep this method in the base as the caller. Extract **one checkpoint at a time** and run the build and regression checks after each. Keep the old code for the remaining checkpoints.

### 7a. Validate the frame

**Move:** Frame checks → change this to `Vision.readValidatedTarget()`. Read the cached frame once. Reject null, age ≥ 150 ms, fewer than seven Python values or detection `[0]` below 0.5. Return yaw `[1]`, rounded cluster `[3]` and inches `[5] * 39.37`. Clear stale target data. Keep displaying valid targets even when assist is off.

**Verify:** Test fresh, missing, short and stale samples. Invalid samples must leave manual steering available. **If it breaks:** Compare raw indices and timestamps. Do not reuse the last valid frame.

### 7b. Select the alliance

**Move:** `getAlliance()` → change this to `getDriverAlliance()` in the abstract base and **both** overrides together. Keep Red = 1 and Blue = 2. `clusterAllowed()` → change this to `isTargetForAlliance()` in the base. The camera reports a cluster; the OpMode decides whether to use it.

**Verify:** Red accepts 0 and 1; Blue accepts 2 and 3. Both reject out-of-range clusters. **If it breaks:** Check the practice child and distinguish cluster numbers from AprilTag IDs. Verify Blue labels against the deployed script.

### 7c. Calculate assisted motion

**Move:** Motion math → change this to `TeleOpAimController.computeDriveCorrection()`. Create one controller outside the loop. Pass distance, yaw, turn rate and time. Keep the existing axial PIDF history, including the integral time check. Use measured distance minus 63.5 inches, default P = 0.06, I/D/F = 0. Preserve yaw damping and the final sign reversal. Clamp each correction to ±0.30.

```java
// Proposed caller: forward and turn start with manual requests.
if (gamepad1.right_trigger >= 0.5 && validTarget) {
    forward = correction.forward;
    turn = correction.turn;
}
drivetrain.drive(forward, strafe, turn);
```

**Verify:** Below 0.5, steer manually. Above it, test near/far, left/right and manual strafe. **If it breaks:** Check radians versus degrees and the final `yaw = -autoYaw` sign. Do not pass inches into the angle-based `AimController`.

### 7d. Decide whether to feed

**Move:** Permission logic → change this to `LaunchReadiness.evaluateFeedPermission()`. Return permission and a reason, not a servo write. Require assist, an accepted target, yaw within ±2°, distance within ±2 inches and velocity within 41 ticks/s of target. Preserve the configurable good-reading threshold, initially one.

First compare the proposed result in telemetry without driving the gate. The original reads the previous flag, resets the count on misalignment, decrements it at low speed and can leave permission set on target loss. **Intentional change requiring mentor review:** compute permission before commanding the gate, reset stale permission and count on invalid input, and require consecutive good readings. Keep manual feed independent.

**Verify:** Unloaded, release the trigger, lose the target and drop speed separately. With manual feed released, the revised decision must close the gate on each failure. **If it breaks:** STOP. Compare target age, count, reason and gate order before enabling automatic feed.

## Slice 8: Flower

**Move.** Flower button handling → change this to `requestFlowerMotion()`. Create `Flower implements Subsystem` for `flower`, BRAKE, current reporting and power. The base requests +0.3 for gamepad 2 A, -0.3 for B, zero otherwise. A wins if both are pressed. Zero power on STOP.

**Verify:** Check both directions, simultaneous buttons and release. **If it breaks:** Check sign and BRAKE. Do not apply autonomous hold power in TeleOp. Leave `AutoBase` as the sole auto owner until the final handoff.

## Slice 9: Status lights

**Move.** `updateLEDS()` → change this to `StatusLights.displayBallCount()`. Map `lightLeft` and `lightRight` once. Call `lights.displayBallCount(rollers.getBallCount())`. Counts 0 through 4 select off, red, orange, yellow and green at 0, 0.28, 0.32, 0.35 and 0.50. No intake writes belong here.

`blendColor()` → change this to `interpolateLedPosition()` only if retained. It is unused. The timers and extra colors do not currently produce blinking.

**Verify:** Inject counts 0 through 4 and compare both lights. **If it breaks:** Check the two servo names and positions, then confirm the count separately.

## Slice 10: Telemetry and the Robot handoff

**Move.** `updateTelemetry()` → change this to `addDriverTelemetry()`. `order()` → change this to `formatTelemetryKey()`; its current prefix is literal `e` characters. Keep `LaunchBlockReason` and its constructor; leave `toString()` intact and change the display helper to `launchStatusLabel()` if needed.

Keep target, lock, block reason, measured distance, yaw and distance errors, alignment, requested and measured ticks/s, velocity error, readiness, good readings, motor currents and count. Remove the base's send only when `Robot` takes over.

`runOpMode()` is an SDK override. Keep its name. For its extracted active-loop body, change this to `runDriverCycle()`.

1. [Register the new owners](../architecture.md#add-a-subsystem). If `Robot` now initializes `Flower` for auto, replace `AutoBase`'s direct mapping, hold and cleanup in the same change. Preserve optional hardware behavior and autonomous hold. Keep TeleOp-only settings out of auto.
2. Replace temporary subsystem construction with one `new Robot(hardwareMap, telemetry)` using the original SDK telemetry. Use `robot.drive`, `robot.vision`, `robot.odo`, `robot.intake`, `robot.launcher` and the new fields. Remove duplicate lifecycle calls and `MultipleTelemetry` wrapping.
3. Add a readiness query backed by `Robot`'s private `initOk` flags. Abort before issuing commands if a required device was skipped. A non-null subsystem is not proof of successful setup.
4. Preserve sensor timing. `robot.update()` currently refreshes sensors **after** driver decisions. Seed samples during INIT and recheck frame age at use. If precise same-pass measurements are required, split sensor sampling from output application and test both modes. Do not call the entire update twice.

```java
// Proposed final lifecycle, after implementing readiness and the driver cycle.
robot = new Robot(hardwareMap, telemetry);
try {
    robot.init();
    if (!robot.isTeleOpReady()) return;
    while (opModeInInit()) {
        robot.update();
        idle();
    }
    while (opModeIsActive()) {
        runDriverCycle();
        robot.update();
    }
} finally {
    robot.stop();
}
```

**Verify:** STOP during INIT and during operation. Check for one telemetry frame per pass, no duplicate writers, stopped camera and motors, closed gate and safe light state. Recheck autonomous Pinpoint, camera, flower and launcher behavior.

**If it breaks:** Return to the passing individual owners. Compare lifecycle order, missing devices and sensor age before changing tuning.

## Finish only after both alliances pass

With teammate review, move the tested practice implementation into `MainTeleOpBase`, preserving both competition registration names and matching alliance overrides. Disable the practice entries. Build and repeat the full checks using the actual registered programs. If either fails, restore the last verified competition implementation. Record the build, hardware results, intentional differences and unresolved issues in the [weekly guide](../opmodes.md#weekly-student-update) and [pull request](../workflow.md).
