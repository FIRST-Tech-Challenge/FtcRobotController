package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp
public class TestDrivingField extends OpMode {


    DcMotor leftBack,leftFront,rightBack,rightFront,intake, secondIntake,launcher;

    Servo lifter;

    private IMU imu;

    @Override
    public void init() {


        leftBack = hardwareMap.get(DcMotor.class,"leftBack");
        leftFront = hardwareMap.get(DcMotor.class,"leftFront");
        rightBack = hardwareMap.get(DcMotor.class,"rightBack");
        rightFront = hardwareMap.get(DcMotor.class,"rightFront");
        intake = hardwareMap.get(DcMotor.class,"intake");
        secondIntake = hardwareMap.get(DcMotor.class,"topLoad");
        launcher = hardwareMap.get(DcMotor.class,"launcher");

        lifter = hardwareMap.get(Servo.class,"lifter");

        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);

        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        secondIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        secondIntake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        secondIntake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        imu = hardwareMap.get(IMU.class ,"imu");

        RevHubOrientationOnRobot RevOrientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD );

        imu.initialize(new IMU.Parameters(RevOrientation));
    }


    @Override
    public void loop() {


        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x * 1.1;
        double rotate = gamepad1.right_stick_x;

        double theta = Math.atan2(forward, strafe);
        double r = Math.hypot(strafe, forward);

        theta = AngleUnit.normalizeRadians(theta-
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS)
                );

        double newForward = r * Math.sin(theta);
        double newStrafe = r * Math.cos(theta);

       double denominator = Math.max(Math.abs(newForward) + Math.abs(newStrafe) +  Math.abs(rotate), 1);
       double leftBackPower = (newForward - newStrafe + rotate) / denominator;
       double leftFrontPower = (newForward + newStrafe +  rotate) / denominator;
       double rightBackPower = (newForward + newStrafe - rotate) / denominator;
       double rightFrontPower = (newForward - newStrafe - rotate) / denominator;

        leftBack.setPower(leftBackPower);
        leftFront.setPower(leftFrontPower);
        rightBack.setPower(rightBackPower);
        rightFront.setPower(rightFrontPower);


        if (gamepad1.left_trigger_pressed) {
            intake.setPower(2);
            secondIntake.setPower(2);
        } else {
            intake.setPower(0);
            secondIntake.setPower(0);
        }

        if (gamepad1.right_trigger_pressed) {
            intake.setPower(-2);
            secondIntake.setPower(-2);
        }

        if (gamepad2.left_trigger_pressed) {
            lifter.setPosition(0);
        } else {
            lifter.setPosition(1.5);
        }

        if (gamepad2.right_trigger_pressed) {
            launcher.setPower(0.65);
        } else {
            launcher.setPower(0);
        }


    }

}
