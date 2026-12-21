# Red autonomous and TeleOp

**Living page, not final.** Students [review this weekly](opmodes.md#weekly-student-update). December 21, 2026: code review only. Hardware results not recorded here.

## Red autonomous

Select **Competition**. All three programs start the flywheel while scanning on pipeline 0. A fresh tag in the selected range triggers the shot sequence. If the scan expires, the wheel stops and the robot continues to parking without shooting.

On a match, `shoot()` waits for 5 seconds of **total** spin time, then feeds for 4 seconds. It does not wait for a velocity threshold. Distances below are inches, headings are absolute and each movement ends with a 250 ms pause. Default power magnitude is 0.5.

### RedAudience

**Tags 34 to 37 · Scan up to 8 seconds**

1. Drive 12 inches and turn to 89°.
2. Drive 30 inches and turn to 4°.
3. Drive 77 inches and turn to 70°.
4. Drive 10 inches, push forward for 1.5 seconds and reverse for 0.25 seconds.

### RedScoring

**Tags 30 to 33 · Scan up to 10 seconds**

Drive 24 inches, turn to -90°, drive 41 inches and reverse for 0.25 seconds.

### RedScoringStars

**Tags 30 to 33 · Scan up to 10 seconds**

On detection, wait 0.3 seconds **before calling** `shoot()`. That wait overlaps spin-up if the wheel is still accelerating. The parking sequence drives 24 inches and reverses for 0.25 seconds without turning.

```java
// RedScoringStars.runRoutine()
if (scanForTip(RobotConstants.TAG_RED_SCORING_MIN, RobotConstants.TAG_RED_SCORING_MAX,
        LauncherConfig.LONG_SCAN_TIME)) {
    waitSeconds(0.3);
    shoot();
} else {
    robot.launcher.stopFlywheel();
}
```

!!! warning "During practice"
    Check **Step** and **Last shot** against the selected program. A timeout can explain a skipped shot. If the robot moves but Pinpoint stays fixed, press STOP. Distance and turn steps have no independent timeout.

## Main TeleOp Red

Select **Main TeleOp Red** in **Main**. The feeder moves to 0.04 at INIT. Expect flywheel spin at START. Use the [shared gamepad controls](opmodes.md#main-teleop-red-and-blue).

`MainTeleOpRed.getAlliance()` returns `ALLIANCE_RED`. The shared loop accepts Python cluster **0** (Red Scoring) or **1** (Red Audience) from pipeline 3. These are cluster numbers, not the autonomous tag IDs.

Hold gamepad 1's right trigger at 0.5 or more with a valid Red target. The robot controls distance and turn while you strafe. Check **Target**, **Yaw Error**, **Distance Error** and **Launcher Ready**. Defaults are 63.5 inches with ±2 inches of tolerance, ±2° yaw and 1880 ±41 ticks per second.

The gate reads the prior loop's automatic launch flag. A lost target may leave it set. Press STOP if feeding continues unexpectedly. Both alliances use the [same loop order](blue-teleop.md#follow-one-control-loop) and [ball indicators](blue-teleop.md#read-the-ball-indicators).

**Source:** [Red routes](https://github.com/Aedificatores8581/FtcRobotController24481/tree/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto) · [MainTeleOpRed](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOpRed.java)
