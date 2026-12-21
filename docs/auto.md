# Auto Base and Op Modes

**Living page, not final.** Students [review this weekly](opmodes.md#weekly-student-update) and update the tag scans, shot timing and parking routes as autonomous changes. December 21, 2026: code review only. Hardware results not recorded here.

Choose **Competition** on the Driver Station. Blue and Red start on opposite sides of the field. Select the program for your alliance and starting position. Opposite starts can use the same robot-relative moves, but look for different AprilTags.

## How the auto op modes extend `AutoBase`

All six programs inherit `AutoBase.runOpMode()`. The base prepares the hardware, updates telemetry while waiting for START, applies the start delay and calls the selected class's `runRoutine()`. The child chooses the tag range, scan time and parking moves. The base supplies the scan, shot and movement helpers, then stops `Robot` and releases the flower in `finally`.

![Flywheel starts during the scan. A matching tag leads to a timed shot. A timeout skips the shot. Both paths continue to parking.](assets/auto-flow.svg)

## Follow the shot decision

1. **INIT:** `AutoBase.runOpMode()` initializes `Robot` and holds the flower up with BRAKE and power `-0.15` if present. Check pose and hardware warnings while the robot is still.
2. **START:** After the configured delay (default zero), `runRoutine()` starts the flywheel at 1920 ticks per second. `scanForTip()` looks for a fresh tag in the selected range on pipeline 0. The code treats a match as a tipped hive. It does not measure the hive angle.
3. **Match:** `shoot()` waits until the flywheel has spun for 5 seconds total. It opens the feeder and runs intake and transfer for 4 seconds, then shuts them down, closes the gate and stops the wheel. Velocity is logged, not used to authorize the shot.
4. **Timeout:** The flywheel stops without feeding. Both outcomes call `leaveAndPark()`.

For example, a match 2 seconds into the scan leaves 3 seconds of spin time. A match at 6 seconds normally starts feeding immediately. `RedScoringStars` adds a short wait before calling `shoot()`.

In `BlueScoring.runRoutine()`, `leaveAndPark()` sits outside the conditional. A missed tag does not cancel parking:

```java
if (scanForTip(RobotConstants.TAG_BLUE_SCORING_MIN, RobotConstants.TAG_BLUE_SCORING_MAX)) {
    shoot();
} else {
    robot.launcher.stopFlywheel();
}

leaveAndPark();
```

## Choose the parking route

Distances are in inches. Headings are absolute relative to the starting heading, with positive angles to the left. These are commands, not measured endpoints. Each movement ends with a stop and a 250 ms pause. The default power magnitude is 0.5.

### Blue Scoring and Red Audience

**Long route · 8-second scan.** `BlueScoring` accepts tags 42 to 45. `RedAudience` accepts tags 34 to 37.

1. Drive 12 inches. Turn to 89°.
2. Drive 30 inches. Turn to 4°, nearly facing the original direction.
3. Drive 77 inches. Turn to 70°.
4. Drive 10 inches, push forward for 1.5 seconds to square against the wall, then reverse for 0.25 seconds.

### Red Scoring and Blue Audience

**Right-turn route · 10-second scan.** `RedScoring` accepts tags 30 to 33. `BlueAudience` accepts tags 38 to 41.

Drive 24 inches, turn right to -90°, drive 41 inches, then reverse for 0.25 seconds.

### Stars variants

**Short route · 10-second scan.** `RedScoringStars` and `BlueAudienceStars` use the same tag ranges as their respective right-turn programs.

Drive 24 inches and reverse for 0.25 seconds. This version omits the turn and the 41-inch leg.

Only `RedScoringStars` waits 0.3 seconds after detection. That wait overlaps any remaining spin-up time:

```java
if (scanForTip(RobotConstants.TAG_RED_SCORING_MIN, RobotConstants.TAG_RED_SCORING_MAX,
        LauncherConfig.LONG_SCAN_TIME)) {
    waitSeconds(0.3);
    shoot();
} else {
    robot.launcher.stopFlywheel();
}
```

## Check a run

Watch **Step**, **Match time** and **Last shot** on the Driver Station. If the robot parks without firing, check the scan log for the selected tag range. A gate-open log confirms a command, not a scored ball.

!!! warning "Watch Pinpoint during movement"
    The distance and turn loops have no individual timeout. If the robot moves but the pose stays fixed, press **STOP**. The match timer only reports elapsed time.

Read [AutoBase.java](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto/AutoBase.java) and the [six route classes](https://github.com/Aedificatores8581/FtcRobotController24481/tree/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto). See [movement helpers](base-opmodes.md#read-the-existing-helper-contracts) for distance and heading rules. [TeleOp](teleop.md) uses a different aiming pipeline.
