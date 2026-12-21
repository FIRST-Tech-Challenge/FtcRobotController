# Constants and tuning

Start in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`. The three settings classes live beside `Robot.java`. Choose by **what the value describes** and **when the code reads it**. Current match settings and behavior belong in the [weekly competition guide](opmodes.md).

## RobotConstants: what the program expects

```java
// RobotConstants.java (selected fields)
public static final String FRONT_LEFT_MOTOR = "FL";
public static final String LAUNCHER_MOTOR = "launcher";
public static final double PINPOINT_X_OFFSET_MM = -8.0;
public static final double AUTO_POWER = 0.5;
```

`RobotConstants` describes the shared hardware layout, motor directions, odometry pod type and offsets, tag ranges and autonomous defaults. Its private constructor prevents instances. `static` means a field belongs to the class. `final` prevents reassignment. Refer to `RobotConstants.FRONT_LEFT_MOTOR` directly, without creating a `RobotConstants` object.

For example, the drivetrain looks up the name `FL` in the SDK hardware map. That name must match the active configuration exactly. Changing Java does not rename a device on the Control Hub. Likewise, Pinpoint offsets are in **millimeters**, even though route distances are in **inches**. Source changes require a [rebuild and install](build.md).

## LauncherConfig: how the scoring sequence behaves

```java
@Config
public class LauncherConfig {
    public static double TARGET_VELOCITY = 1920;
    public static double SPINUP_SECONDS = 5.0;
    public static double SHOOT_TIME = 4.0;
    // Other settings omitted.
}
```

The launcher motor name and direction are part of the hardware setup. Its velocity target, PIDF gains and feeder positions are values the team tests. `LauncherConfig` exposes these as mutable `public static` fields through Dashboard's `@Config`. Intake and transfer powers, scan windows, shot timing and flower hold are here because they participate in scoring.

`static` means different users of that field see the same value in the running app. A fresh `Robot` does not reset it. Dashboard changes do not edit Java and are lost when the app restarts.

### When does a change take effect?

Look at the beginning of `Launcher.spinUp()`. The early return runs **before** the new settings are read:

```java
if (spinning) return;
flywheel.setVelocityPIDFCoefficients(LauncherConfig.KP, LauncherConfig.KI,
        LauncherConfig.KD, LauncherConfig.KF);
flywheel.setVelocity(LauncherConfig.TARGET_VELOCITY);
spinning = true;
spinTimer.reset();
```

- `Launcher.spinUp()` sends PIDF and target velocity when it transitions to spinning. Calling it again while spinning returns immediately. `Launcher.update()` reads the current target for telemetry, so an edited display target can differ from the last command sent to the motor.
- `Intake.on()` reads both powers when called. Changing a setting does not itself trigger `on()`. The feeder likewise reads its position when commanded.
- `AutoBase.scanForTip()` receives a timeout value for that scan. `shoot()` checks elapsed spin time. Fields such as `STEADY_CHECKS` used in test programs do not turn that helper into a velocity check.

## AimConfig: how shared aiming interprets a target

`AimConfig` is also a Dashboard `@Config` class. It separates camera tilt, maximum frame age, angular gains, deadbands and output limits from launcher speed. Aiming calculations and camera freshness are different questions from whether a flywheel is ready.

Check the selected OpMode before tuning. `MainTeleOpBase` has its own Dashboard fields such as `vel` and `AXIAL_TARGET_INCHES`. A similarly named setting in a shared class does not automatically control that loop.

## Verify a change

1. Open the selected OpMode. Follow its method calls to the line that writes the device. In Android Studio, use **Find Usages** on the setting to confirm the reader.
2. Record the starting value, unit, test conditions and expected result. Change one value at a time under supervision. Reissue the command safely if the method only reads the value on entry.
3. Compare requested and measured values. For a flywheel use encoder ticks per second, not RPM. A displayed target alone is not a measurement.
4. Record the verified default in source, review the diff, rebuild and repeat the check after restarting. Update the weekly guide if the change affects drivers or a route.

**Source:** [RobotConstants](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/RobotConstants.java) · [LauncherConfig](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/LauncherConfig.java) · [AimConfig](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/AimConfig.java)
