# Blue autonomous

**Living page, not final.** Students [review this weekly](opmodes.md#weekly-student-update) and update the tag scans, shot timing and parking routes as autonomous changes. December 21, 2026: code review only. Hardware results not recorded here.

Choose **Competition** on the Driver Station. All three Blue routines start with one chance to shoot the preload. The starting side determines which AprilTags count and which route the robot takes afterward.

![Flywheel starts during the scan. A matching tag leads to a timed shot. A timeout skips the shot. Both paths continue to parking.](assets/auto-flow.svg)

## Follow the shot decision

1. **INIT:** `AutoBase.runOpMode()` initializes `Robot` and holds the flower up with BRAKE and power `-0.15` if present. Check pose and hardware warnings while the robot is still.
2. **START:** After the configured delay (default zero), `runRoutine()` starts the flywheel at 1920 ticks per second. `scanForTip()` looks for a fresh tag in the selected range on pipeline 0. The code treats a match as a tipped hive. It does not measure the hive angle.
3. **Match:** `shoot()` waits until the flywheel has spun for 5 seconds total. It opens the feeder and runs intake and transfer for 4 seconds, then shuts them down, closes the gate and stops the wheel. Velocity is logged, not used to authorize the shot.
4. **Timeout:** The flywheel stops without feeding. Both outcomes call `leaveAndPark()`.

For example, a match 2 seconds into the scan leaves 3 seconds of spin time. A match at 6 seconds starts feeding immediately. Neither case restarts the spin timer.

## Choose the parking route

Distances are in inches. Headings are absolute relative to the starting heading, with positive angles to the left. These are commands, not measured endpoints. Each movement ends with a stop and a 250 ms pause. The default power magnitude is 0.5.

### BlueScoring

**Tags 42 to 45 · Scan up to 8 seconds**

In `BlueScoring.runRoutine()`, `leaveAndPark()` sits outside the conditional. Trace both outcomes to see why a missed tag does not cancel parking:

```java
if (scanForTip(RobotConstants.TAG_BLUE_SCORING_MIN, RobotConstants.TAG_BLUE_SCORING_MAX)) {
    shoot();
} else {
    robot.launcher.stopFlywheel();
}

leaveAndPark();
```

1. Drive 12 inches. Turn to 89°.
2. Drive 30 inches. Turn to 4°, nearly facing the original direction.
3. Drive 77 inches. Turn to 70°.
4. Drive 10 inches, push forward for 1.5 seconds to square against the wall, then reverse for 0.25 seconds.

### BlueAudience

**Tags 38 to 41 · Scan up to 10 seconds**

Drive 24 inches, turn right to -90°, drive 41 inches, then reverse for 0.25 seconds.

### BlueAudienceStars

**Tags 38 to 41 · Scan up to 10 seconds**

Drive 24 inches and reverse for 0.25 seconds. This version omits the turn and the 41-inch leg.

## Check a run

Watch **Step**, **Match time** and **Last shot** on the Driver Station. If the robot parks without firing, check the scan log for the selected tag range. A gate-open log confirms a command, not a scored ball.

!!! warning "Watch Pinpoint during movement"
    The distance and turn loops have no individual timeout. If the robot moves but the pose stays fixed, press **STOP**. The match timer only reports elapsed time.

Read [AutoBase.java](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto/AutoBase.java) for shared behavior and the [three Blue classes](https://github.com/Aedificatores8581/FtcRobotController24481/tree/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto) for route commands. [Blue TeleOp](blue-teleop.md) uses a different aiming pipeline.
