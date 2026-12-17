package org.firstinspires.ftc.masters;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.masters.mechanisms.FirstRobotBoard;
import org.firstinspires.ftc.masters.components.Outake;
import org.firstinspires.ftc.masters.components.Init;
import org.firstinspires.ftc.masters.components.Intake;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "biobuzz Teleop")
public class FirstOpmodeBiobuzz extends LinearOpMode {
    boolean flowerIntakeToggle = false;

    Init init;

    Intake intake;
    Outake outake;

    DcMotorEx frontLeft;
    DcMotorEx backLeft;
    DcMotorEx frontRight;
    DcMotorEx backRight;

    public void initializeHardware(){

        frontRight = init.getFrontRight();
        frontLeft = init.getFrontLeft();
        backRight = init.getBackRight();
        backLeft = init.getBackLeft();

    }
    public void runOpMode() throws InterruptedException {

        init = new Init(hardwareMap);
        outake = new Outake(init);
        intake = new Intake(init, outake);
        intake.rampUp();


        initializeHardware();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad2.dpadRightWasPressed()) {
                intake.intakeOn();
                //outake.down();
            }
            if (gamepad2.dpadLeftWasPressed()) {
                intake.intakeReverse();
            }
            if (gamepad2.dpadDownWasPressed()) {
                intake.intakeOff();
            }

            if (gamepad2.a) {
                outake.launch(1);
            } else if (gamepad2.right_bumper) {
                outake.down();
            } else  {
                outake.hold();
            }
//            if (gamepad2.b) {
//                outake.launch(4);
//            }
//            if (gamepad2.x) {
//                outake.launch(2);
//            }
//            if (gamepad2.y) {
//                outake.launch(3);
//            }

            if (gamepad2.dpadUpWasPressed()) {
                if (!flowerIntakeToggle) {
                    intake.rampDown();
                    flowerIntakeToggle = !flowerIntakeToggle;
                } else {
                    intake.rampUp();
                    flowerIntakeToggle = !flowerIntakeToggle;
                }
            }
//            if (gamepad2.left_stick_y<-0.2) {
//                lift.liftBot();
//            }
//            if (gamepad2.left_stick_y>0.2) {
//                lift.lowerBot();
//            }

            cartesianDrive(Math.pow(gamepad1.left_stick_x, 3), -Math.pow(gamepad1.left_stick_y, 3), Math.pow((gamepad1.right_trigger * .8) - (gamepad1.left_trigger * .8), 3));
        }
    }


    public void cartesianDrive(double x, double y, double t) {

        if (Math.abs(y) < 0.2) {
            y = 0;
        }
        if (Math.abs(x) < 0.2) {
            x = 0;
        }

        double leftFrontPower = y + x + t;
        double leftRearPower = y - x + t;
        double rightFrontPower = y - x - t;
        double rightRearPower = y + x - t;

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(t), 1);

        leftFrontPower /= denominator;
        leftRearPower /= denominator;
        rightFrontPower /= denominator;
        rightRearPower /= denominator;

        frontLeft.setPower(leftFrontPower);
        backLeft.setPower(leftRearPower);
        frontRight.setPower(rightFrontPower);
        backRight.setPower(rightRearPower);
    }
}
