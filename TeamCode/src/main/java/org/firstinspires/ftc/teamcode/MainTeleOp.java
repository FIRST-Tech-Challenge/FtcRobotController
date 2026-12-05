package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.robot.RobotThink;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Main TeleOp")
public class MainTeleOp extends LinearOpMode {
    @Override
    public void runOpMode() {
        // Create robot object
        RobotThink robot = new RobotThink(hardwareMap);
        boolean toggle1;
        boolean toggle2;
        waitForStart();

        while (opModeIsActive()) {
            // Intake, transfer, outtake code
            // First parameter power, second parameter keybind
            toggle1 = gamepad1.aWasPressed();
            toggle2 = gamepad1.bWasPressed();
            robot.intake.power(-0.4, toggle1);
            robot.transfer.power(0.5, toggle1);
            robot.intake.power(0.4, toggle2);
            robot.transfer.power(-0.3, toggle2);
            robot.outtake.power(-0.75, gamepad1.yWasPressed());
            robot.flowerattacker.power(1,gamepad1.right_bumper);
            robot.flowerattacker.power(-1,gamepad1.left_bumper);

            // set power for driving
            double forward = -0.8*(gamepad1.left_stick_y);
            double right = 0.8*(gamepad1.left_stick_x);
            double rotate = 0.5*(gamepad1.right_stick_x);

            robot.drivetrain.drive(forward, right, rotate);

        }
    }
}
