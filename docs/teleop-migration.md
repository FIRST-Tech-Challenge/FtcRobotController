# Build a TeleOp with Robot and subsystems

Build **Practice: Drive and Intake**. By the end, the left stick moves the robot, the right stick turns it, and one press of the right bumper toggles the intake and transfer. The subsystems handle the motor powers.

You need a [working build](build.md#build-without-installing), a feature branch and a mentor for hardware tests. You can complete the coding steps without a robot.

## 1. Map a driver input to a subsystem

Open `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/` in Android Studio.

For a before-and-after comparison, open `deprecated/StandaloneTeleOp.java` and leave it disabled. This tutorial uses `LinearOpMode`, which runs your code in `runOpMode()`. The `TeleOpMainExample.java` template uses the iterative `OpMode` API instead.

Choose **one** behavior to move first. For the drivetrain, keep the three stick inputs. Replace the wheel calculations, motor setup and `setPower()` calls with a single request:

```java
robot.drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
```

Read it from left to right: `robot` is the whole robot, the first `drive` is its drivetrain, and `drive(...)` is the method you call. The minus sign makes pushing the left stick forward a positive request. The drivetrain applies the request when you call `robot.update()`.

## 2. Create a practice class

Right-click the `teleop` package. Choose **New → Java Class**, enter `PracticeDriveIntake`, then replace the entire file with this example. Keep `@Disabled` until you finish the build check.

```java
package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.Robot;

@Disabled
@TeleOp(name = "Practice: Drive and Intake", group = "Practice")
public class PracticeDriveIntake extends LinearOpMode {
    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap, telemetry);
        try {
            robot.init();
            while (opModeInInit()) {
                robot.telemetry.addLine("Check for skipped hardware before START");
                robot.update();
                idle();
            }
            waitForStart();
            if (isStopRequested()) return;

            while (opModeIsActive()) {
                double forward = -gamepad1.left_stick_y;
                double strafe = gamepad1.left_stick_x;
                double turn = gamepad1.right_stick_x;

                // Limit wheel power to 25%, even with several inputs at once.
                double sum = Math.abs(forward) + Math.abs(strafe) + Math.abs(turn);
                double scale = 0.25 / Math.max(1.0, sum);
                robot.drive.drive(forward * scale, strafe * scale, turn * scale);

                if (gamepad1.rightBumperWasPressed()) {
                    robot.intake.toggle();
                }

                robot.telemetry.addData("Practice", "Drive limit 25%%, turn %.2f", turn);
                robot.update();
            }
        } finally {
            robot.stop();
        }
    }
}
```

The two loops run at different times. The first shows initialization warnings while you wait. The second handles controls after START. `finally` runs even if you press STOP before driving.

`rightBumperWasPressed()` reports a new press. Reading `right_bumper` instead would toggle the motors repeatedly while you held the button. The drive limit applies **only to the wheels**. `intake.toggle()` uses the normal intake and transfer powers.

## 3. Build and check the controls

1. From the repository root, run `./gradlew :TeamCode:assembleDebug` or `.\gradlew.bat :TeamCode:assembleDebug` on Windows. Fix the first error before continuing.
2. With your mentor, remove just `@Disabled` from the practice class. [Install the updated app](build.md#install-on-the-control-hub). Select **Practice: Drive and Intake** in the **Practice** group.
3. Secure the robot with the wheels clear, remove game pieces and keep hands clear of rollers and the feeder. Assign someone to STOP. Keep the robot still and press **INIT**. `Robot` initializes all five subsystems, including the camera and launcher. The feeder can move during INIT.
4. If telemetry says **WARNING skipped**, press STOP. [Check the device names](subsystems.md) before continuing. The example does not automatically block START.
5. Press **START** with the sticks centered. The wheels, intake and flywheel should be idle. Move one stick at a time. Verify forward, right strafe and clockwise turn, then verify the wheels stop at center.
6. Tap the right bumper. Both rollers should run. Hold the button: they should not chatter. Release and press again: both should stop. Check **Intake + transfer** on telemetry.
7. Press **STOP** and verify all motion ends. Restore `@Disabled` before sharing a practice-only class.

## 4. Add another mechanism

Make one change, build, and repeat the bench check. Give each motor one owner. If a subsystem controls it, don't also call `hardwareMap.get()` or `setPower()` for that motor in your OpMode.

**Intake.** Replace `intakeActive`, the motor lookup and both power branches with `robot.intake.toggle()`. The old standalone program ran one motor at `+0.8`. The shared implementation runs `intake` at `-0.8` and `transfer` at `+0.7`. Verify the directions. `off()` stops both; it does not eject.

**Flywheel.** For a supervised, unloaded spin test, insert this block just before the active loop's final `robot.update()`. Hold X to spin; release X to stop. The gate stays closed. This is a practice binding, not the competition toggle.

```java
robot.launcher.retractFeeder();
if (gamepad1.x) {
    robot.launcher.spinUp();
} else {
    robot.launcher.stopFlywheel();
}
```

`spinUp()` sends the target once and ignores repeated calls until stopped. Check **Flywheel** in ticks per second. The disabled example targets 1150; the subsystem defaults to 1920. Review the target with a mentor **before** the spin test.

**Feeder.** `feed()` opens the gate immediately. `retractFeeder()` closes it. Neither checks speed nor starts the intake. Decide when a shot is allowed and close the gate whenever permission is lost.

**Aiming.** Before adding an aim button, [check which vision pipeline you're using](opmodes.md#preserve-the-aiming-contract). Verify the target and yaw in telemetry before commanding a turn.

## 5. Ask for review

Check that your practice class has one `new Robot(...)`, no motor lookups, one `robot.update()` per loop pass, and `robot.stop()` in `finally`. In the [pull request](workflow.md), list your controls and the expected response to each one. Tell the reviewer which checks you ran on hardware and which you only compiled.
