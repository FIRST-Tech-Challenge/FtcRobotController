# To-do: Port both Main TeleOps to Robot

**Open student project.** Neither competition program has been changed by this guide. The **before** blocks are excerpts from [MainTeleOpBase.java](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOpBase.java). The **after** blocks are proposed steps, not a complete replacement class.

`MainTeleOpBlue` and `MainTeleOpRed` already share the driver loop. Each child answers one question: which alliance? Keep `getAlliance()` there. Change their shared base once. The base decides what drivers want; a subsystem owns each device and knows how to carry out the request.

## 1. Record the baseline

- [ ] Start a [feature branch](../workflow.md). Build the original app, then complete [Practice: Drive and Intake](../teleop-migration.md) before touching competition code.
- [ ] With a driver, record expected behavior from the [shared controls](../opmodes.md), [Blue](../blue-teleop.md) and [Red](../red.md#main-teleop-red) guides. Include INIT, START, press, hold, release, simultaneous inputs, lost target and STOP.
- [ ] Use a disabled practice entry with a unique name while porting. Keep the competition entries usable until both alliances pass the same checks. Build after each extraction.

## 2. Give each device one owner

**Before:** `initRobot()` maps devices and `runOpMode()` builds its own telemetry.

```java
launcher = hardwareMap.get(DcMotorEx.class, "launcher");
intake = hardwareMap.get(DcMotorEx.class, "intake");
transfer = hardwareMap.get(DcMotorEx.class, "transfer");
```

**After:** In the practice base, declare `protected Robot robot;`. Import `org.firstinspires.ftc.teamcode.Robot`. Use this lifecycle outline once the device owners below are ready:

```java
robot = new Robot(hardwareMap, telemetry);
try {
    robot.init();
    while (opModeInInit()) {
        robot.telemetry.addLine("Check configuration before START");
        robot.update();
        idle();
    }
    if (isStopRequested()) return;
    while (opModeIsActive()) {
        // Read controls and sensors, resolve requests, add driver telemetry.
        robot.update();
    }
} finally {
    robot.stop();
}
```

`Robot.init()` initializes **all five** subsystems. Do not run the old `initRobot()` beside it. Stage extractions in the practice version and leave unmigrated features disabled there. Remove duplicate hardware lookups, motor setup and `MultipleTelemetry` wrapping. Keep motor handles private inside their owner.

`Robot` skips failed initializations but does not block direct commands. Before enabling the port, add a readiness check for required devices or abort on failed setup. Never proceed past a skipped required device.

## 3. Move wheel writes to Drivetrain

**Before:** `drive()` combines stick inputs and writes each wheel. For example:

```java
frontLeftPower = axial + lateral + (turnspeed * yaw);
FL.setPower(frontLeftPower);
```

**After:** Keep the manual input calculation in `MainTeleOpBase.drive()`. Start with manual driving only:

```java
double forward = -gamepad1.left_stick_y;
double strafe = gamepad1.left_stick_x;
double turn = turnspeed * gamepad1.right_stick_x;
robot.drive.drive(forward, strafe, turn);
```

- [ ] Send a request every pass, including zeros. `Drivetrain.update()` mixes and normalizes all four wheels. Compare diagonal motion plus turning with the original, which writes the wheel sums directly.
- [ ] When restoring `autoAim()`, choose manual or assisted forward and turn **before** issuing the single drive request. Keep driver strafe. Do not apply `turnspeed` a second time to automatic yaw. Check the sign against [odometry](../subsystems.md#odometry-robotodo).

## 4. Move rollers and ball sensing to Intake

**Before:** `launcherAndIntake()` owns both the toggle and the power writes:

```java
if (gamepad1.rightBumperWasPressed()) {
    intakeActive = !intakeActive;
}
if (intakeActive) {
    intake.setPower(intakePower);
    transfer.setPower(transferPower);
} else {
    intake.setPower(0);
    transfer.setPower(0);
}
```

**After, normal collection only:** The base detects a new press. `Intake` remembers the state.

```java
if (gamepad1.rightBumperWasPressed()) {
    robot.intake.toggle();
}
```

- [ ] Remove the second `intakeActive` flag. Check the roller directions and transfer power. The toggle alone does **not** restore reverse.
- [ ] Add a proposed `Intake.setReverseOverride(boolean)` that reverses only the intake while preserving the transfer request. On release restore the prior collection state. Test with collection both on and off.
- [ ] Move transfer current sampling from `updateBallCount()` into `Intake`. The current field is a `DcMotor`; a current reading requires a configured `DcMotorEx`. Keep smoothing, thresholds and hysteresis in a separate `BallCounter` calculation. Freeze the estimate when transfer stops.
- [ ] In the base combine both drivers' reverse requests with the full-count override. Remove the intake write from `updateLEDS()`. Only `Intake` should set roller powers.

## 5. Separate launch permission from the gate

**Before:** The base directly sets velocity and servo position:

```java
launcher.setVelocity(launcherActive ? vel : 0);
if ((gamepad1.left_trigger >= 0.3) || (AUTOLAUNCH)){
    feeder.setPosition(0.04);
} else {
    feeder.setPosition(0.3);
}
```

**After, gate only:** Keep the driver's choice in `launcherAndIntake()`. Compute `autoFeedAllowed` in the base from this pass's valid alliance target, aim request, alignment, speed and good-reading count.

```java
boolean manualFeed = gamepad1.left_trigger >= 0.3;
if (manualFeed || autoFeedAllowed) {
    robot.launcher.feed();
} else {
    robot.launcher.retractFeeder();
}
```

- [ ] Start automatic permission at `false` each pass. Today the gate reads the previous flag and some early returns leave it set. Clearing it on target loss changes behavior. Review this with a mentor and verify it unloaded.
- [ ] Keep X toggle and gamepad 2 reverse priority in the base. `Launcher` owns `spinUp()`, `stopFlywheel()`, `reverse()` and `getVelocity()`. Restore the toggle state when reverse ends.
- [ ] Preserve a distinct TeleOp profile: today the speed is 1880 ticks/s and `KI` is 1, versus 1920 and 0 in `LauncherConfig`. Add a parameterized command or profile before replacing `setVelocity()`. Keep autonomous defaults intact. Account for live PIDF changes because shared `spinUp()` ignores repeated calls.
- [ ] Resolve the INIT gate difference (TeleOp 0.04, shared launcher 0.30) with a mentor. Provide a bounded gate trim command for the D-pad. Do not restore raw servo access.

## 6. Restore aiming, flower and feedback

- [ ] **Odometry:** Replace `updateOdometry()` hardware calls with `robot.odo` readings. Add named forward and lateral velocity accessors for the HUD in meters per second. Keep turn rate in radians per second for yaw correction. Check reset behavior and sample timing.
- [ ] **Vision:** Move camera access, tilt, HUD writes and stream shutdown into `Vision`. Add a pipeline 3 Python reader alongside pipeline 0 fiducials. Selecting a pipeline alone does not parse its output. Preserve frame age, length, detection and cluster checks. Keep `clusterAllowed()` in the base.
- [ ] **Aim:** Extract distance and yaw math from `autoAim()` into a controller in `control/`. The current Python distance is meters converted to inches. Do not pass it to the shared angle-based `AimController` as `ty`. Return corrections and readiness to the base, not wheel powers.
- [ ] **Flower and lights:** Add `Flower` and `StatusLights` using the [subsystem registration steps](../architecture.md#add-a-subsystem). Keep A/B priority in the base. Let lights display the count without commanding intake. If `Robot` starts owning the flower, move `AutoBase` hold and cleanup to that same owner before enabling it in auto.
- [ ] **Telemetry:** Keep driver-facing status in `updateTelemetry()` using `robot.telemetry.addData()`. Remove its final `telemetry.update()`. [Robot sends the frame](../lifecycle.md#send-one-telemetry-frame). Check that STOP ends camera streaming as well as motor commands.

## 7. Prove both alliances work

- [ ] [Build and bench-test](../build.md) unloaded with a mentor. Test STOP before START and during operation. Record observed behavior separately from code review.
- [ ] Check both valid clusters per alliance, wrong alliance, stale frames, trigger release, manual feed, reverse, full-count indication and flywheel coast-down. Verify the gate cannot stay open from stale automatic permission.
- [ ] Recheck autonomous initialization, tag pipeline and launcher settings after shared subsystem edits. Document intentional changes and unresolved differences.
- [ ] Update the [weekly competition pages](../opmodes.md#weekly-student-update), request teammate review and keep this to-do open until the team verifies both registered programs.
