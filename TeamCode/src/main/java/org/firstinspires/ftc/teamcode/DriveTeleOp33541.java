package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;

/**
 * Team 33541 driver-controlled drive, FRC-style split arcade (no strafing).
 *
 * gamepad1:
 *   Left stick Y     - drive forward/back
 *   Right stick X    - turn
 *   Right bumper     - hold for slow mode (precise positioning)
 *
 *   Wheel test (robot should be on a stand, wheels off the ground):
 *   X = LF   Y = RF   A = LB   B = RB   - hold to spin that one wheel forward at 30%
 */
@TeleOp(name = "33541: Drive", group = "33541")
public class DriveTeleOp33541 extends LinearOpMode {

    private static final double SLOW_MODE_SCALE = 0.35;
    private static final double WHEEL_TEST_POWER = 0.30;
    private static final double DEADZONE = 0.05;

    @Override
    public void runOpMode() {
        MecanumDrive drive = new MecanumDrive(hardwareMap);

        telemetry.addLine("33541 Drive ready - press START");
        telemetry.addLine("Make sure gamepad1 is assigned (Start + A)");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            String mode;

            if (gamepad1.x || gamepad1.y || gamepad1.a || gamepad1.b) {
                // ---- Wheel test: spin exactly one wheel to check wiring and direction ----
                drive.setPowers(
                        gamepad1.x ? WHEEL_TEST_POWER : 0,   // LF
                        gamepad1.a ? WHEEL_TEST_POWER : 0,   // LB
                        gamepad1.y ? WHEEL_TEST_POWER : 0,   // RF
                        gamepad1.b ? WHEEL_TEST_POWER : 0);  // RB
                mode = "WHEEL TEST";
            } else {
                // ---- Normal driving ----
                // Stick Y is negative when pushed up, so invert it.
                double forward = deadzone(-gamepad1.left_stick_y);
                double turn    = deadzone(gamepad1.right_stick_x);

                double scale = gamepad1.right_bumper ? SLOW_MODE_SCALE : 1.0;
                // Strafe is always 0: left wheels = forward + turn, right wheels = forward - turn.
                drive.drive(forward * scale, 0.0, turn * scale);
                mode = gamepad1.right_bumper ? "SLOW" : "NORMAL";
            }

            telemetry.addData("Mode", mode);
            telemetry.addData("Controls", "L-stick Y=fwd/back  R-stick X=turn  RB=slow");
            telemetry.addData("Wheel test", "X=LF  Y=RF  A=LB  B=RB");
            telemetry.addData("Power LF / RF", "%.2f / %.2f",
                    drive.leftFront.getPower(), drive.rightFront.getPower());
            telemetry.addData("Power LB / RB", "%.2f / %.2f",
                    drive.leftBack.getPower(), drive.rightBack.getPower());
            telemetry.update();
        }

        drive.stop();
    }

    private static double deadzone(double value) {
        return Math.abs(value) < DEADZONE ? 0.0 : value;
    }
}
