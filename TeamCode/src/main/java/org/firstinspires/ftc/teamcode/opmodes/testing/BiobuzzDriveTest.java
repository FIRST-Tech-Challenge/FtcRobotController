package org.firstinspires.ftc.teamcode.opmodes.testing;

/*
Copyright 2026 FIRST Tech Challenge Team 24664

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and
associated documentation files (the "Software"), to deal in the Software without restriction,
including without limitation the rights to use, copy, modify, merge, publish, distribute,
sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all copies or substantial
portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT
NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
*/

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

/**
 * This file contains a minimal example of a Linear "OpMode". An OpMode is a 'program' that runs
 * in either the autonomous or the TeleOp period of an FTC match. The names of OpModes appear on
 * the menu of the FTC Driver Station. When an selection is made from the menu, the corresponding
 * OpMode class is instantiated on the Robot Controller and executed.
 *
 * Remove the @Disabled annotation on the next line or two (if present) to add this OpMode to the
 * Driver Station OpMode list, or add a @Disabled annotation to prevent this OpMode from being
 * added to the Driver Station.
 */


@TeleOp(name = "Test: Drivetrain", group = "Test")

public class BiobuzzDriveTest extends LinearOpMode {

    DcMotor	frontLeft;
    DcMotor	frontRight;
    DcMotor	backLeft;
    DcMotor	backRight;

    @Override

    public void runOpMode() {
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        // Wait for the game to start (driver presses PLAY)
        waitForStart();

        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            double frontLeftPower = gamepad1.left_stick_y;
            double frontRightPower = gamepad1.right_stick_y;
            double backLeftPower = gamepad1.left_stick_x;
            double backRightPower = gamepad1.right_stick_x;

            frontLeft.setPower(frontLeftPower);
            frontRight.setPower(frontRightPower);
            backLeft.setPower(backLeftPower);
            backRight.setPower(backRightPower);

            //document controls
            telemetry.addLine("left joystick y controls front left motor");
            telemetry.addLine("right joystick y controls front right motor");
            telemetry.addLine("left joystick x controls back left motor");
            telemetry.addLine("right joystick x controls back right motor");

            //output power
            telemetry.addData("front left, right", "%5.2f, %5.2f", frontLeftPower, frontRightPower);
            telemetry.addData("back  left, right", "%5.2f, %5.2f", backLeftPower, backRightPower);
            telemetry.addData("Status", "Running");
            telemetry.update();

        }
    }
}
