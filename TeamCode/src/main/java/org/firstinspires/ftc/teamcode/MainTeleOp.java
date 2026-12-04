package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Main TeleOp")
public class MainTeleOp extends LinearOpMode {
    @Override
    public void runOpMode() {
        // Create robot object
        Robot robot = new Robot(hardwareMap);

        waitForStart();

        while (opModeIsActive()) {
            // Intake, transfer, outtake code
            // First parameter power, second parameter keybind
            robot.intake.power(0.4, gamepad1.a);
            robot.transfer.power(-0.5, gamepad1.b);
            robot.outtake.power(0.75, gamepad1.y);

            // Imu code
            // Reset imu if A is pressed, just for testing
//            if (gamepad1.aWasPressed())
//                robot.drivetrain.resetIMU();

            // set power for driving
            double forward = -gamepad1.left_stick_y;
            double right = gamepad1.left_stick_x;
            double rotate = gamepad1.right_stick_x;

            // Drive code
            // If left bumper is held, drive robot relative else, drive field relative
            if (gamepad1.left_bumper)
                robot.drivetrain.drive(forward, right, rotate);
//             else {
//            }
//                robot.drivetrain.driveFieldRelative(forward, right, rotate);

        }
    }
}
