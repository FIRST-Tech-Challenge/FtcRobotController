# Main Teleop Base and Op Modes

**Living page, not final.** Students [review this weekly](opmodes.md#weekly-student-update) with the drivers and update controls, aiming and launch checks as TeleOp changes. December 21, 2026: code review only. Hardware results not recorded here.

## How the teleop modes extend `MainTeleOpBase`

`MainTeleOpBase.runOpMode()` initializes the robot and camera, waits for START, then reads both gamepads, controls the mechanisms, assists aiming and reports feedback until STOP. The two child classes override only `getAlliance()`. The controls stay the same on opposite sides of the field.

Select your alliance in the **Main** group on the Driver Station:

- **Main TeleOp Blue** returns `ALLIANCE_BLUE`. It accepts Blue Scoring (cluster 2) and Blue Audience (cluster 3).
- **Main TeleOp Red** returns `ALLIANCE_RED`. It accepts Red Scoring (cluster 0) and Red Audience (cluster 1).

These are Python cluster numbers, not the individual tag IDs used in [Auto](auto.md).

!!! warning "Before START"
    INIT sets the feeder to 0.04. The flywheel starts enabled and spins at START. For a bench test, unload the robot, lift the wheels and keep everyone clear of the mechanisms.

## Driver controls

### Gamepad 1

- **Drive:** Left stick moves forward, backward and sideways. Right stick X turns with a manual multiplier of 0.8.
- **Collect:** Tap the right bumper to toggle intake and transfer. Hold the left bumper to reverse only the intake.
- **Shoot manually:** X toggles the flywheel. Left trigger at 0.3 or higher opens the gate without an alignment or speed check. D-pad up or down trims that loop's servo request by 0.01. The gate does not start the rollers.
- **Aim:** Hold the right trigger at 0.5 or higher. With an accepted target, the robot controls forward motion and turn. You keep control of strafe.

### Gamepad 2

- **Flower:** Hold A for +0.3 power or B for -0.3. Release both to brake. A wins if both are pressed.
- **Reverse:** Right trigger at 0.7 or higher reverses only the intake. Left bumper overrides flywheel velocity with power `-1` while held.

## Follow one control loop

![Pinpoint updates first. Mechanisms read the prior launch flag. Drive and aim compute the next flag. Ball count, HUD, LEDs and telemetry follow.](assets/teleop-flow.svg)

```java
while (opModeIsActive()) {
    updateOdometry();
    launcherAndIntake();
    drive();
    updateBallCount();
    updateLimelightHUD();
    updateLEDS();
    updateTelemetry();
}
```

`launcherAndIntake()` reads `AUTOLAUNCH` **before** `drive()` calls `autoAim()`. If aiming sets the flag now, the gate sees it on the next pass. Manual feed is independent.

!!! warning "Target loss does not guarantee a closed gate"
    A missing, stale or rejected target can return before the flag clears. Losing alignment can also leave a previous `true` in place. Releasing the aim trigger clears the flag when a valid target reaches the trigger check. Press **STOP** if feeding continues unexpectedly.

## Read the aiming telemetry

`MainTeleOpBase.autoAim()` reads the Python result after checking freshness, detection and alliance. The conversion explains why telemetry uses inches even though the camera reports meters:

```java
aimYaw = py[1];
aimAxial = py[5] * 39.37;
```

1. **Target:** Pipeline 3 must return a result less than 150 ms old with at least seven Python values, a detection flag of at least 0.5 and an allowed cluster. Otherwise the manual wheel commands remain in effect.
2. **Yaw Error** and **Distance Error:** The default limits are ±2° and ±2 inches around 63.5 inches. The controller limits automatic turn and forward commands to ±0.30 each.
3. **Launcher Ready:** Measured velocity must be within 41 ticks per second of 1880. The telemetry label says RPM, but `getVelocity()` returns encoder ticks per second.
4. **Good readings:** An aligned, speed-ready pass adds one. The default launch threshold is one. Misalignment resets the count; low speed while aligned subtracts one. A negative count takes multiple good passes to recover.

## Read the ball indicators

**Off** means zero, **red** one, **orange** two, **yellow** three and **green** four. These are estimates from filtered transfer motor current, not a direct ball sensor. The count freezes when transfer power is at or below 0.05. At four, `updateLEDS()` also commands intake reverse, even if the transfer has since stopped.

## Preserve the aiming contract

Pipeline 3 supplies detection `[0]`, yaw `[1]`, cluster `[3]` and distance `[5]`. The shared `Vision` subsystem starts on pipeline 0 and reads fiducials. `AimController.calculate(txDegrees, tyDegrees, turnRateRadPerS)` takes angles and turn rate, not inches. Read `forward()` and `turn()` after calculating. `isAimed()` checks small output powers, not freshness, alliance or flywheel speed.

Before changing aim, verify the deployed script. `doc/PythonSnapScript.py` and `limelight/PythonSnapScript.py` label Blue tag ranges differently from `RobotConstants`. Compare Java's `updatePythonInputs()` array with the script's `llrobot` indices before relying on HUD indicators.

**Source:** [MainTeleOpBase](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOpBase.java) · [MainTeleOpBlue](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOpBlue.java) · [MainTeleOpRed](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOpRed.java)
