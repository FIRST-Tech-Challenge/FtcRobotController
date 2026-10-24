package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp
public class TestDriving extends OpMode {

    DcMotor leftBack,leftFront,rightBack,rightFront,intake,topLoad,launcher;


    @Override
    public void init() {


        leftBack = hardwareMap.get(DcMotor.class,"leftBack");
        leftFront = hardwareMap.get(DcMotor.class,"leftFront");
        rightBack = hardwareMap.get(DcMotor.class,"rightBack");
        rightFront = hardwareMap.get(DcMotor.class,"rightFront");
        intake = hardwareMap.get(DcMotor.class,"intake");
        topLoad = hardwareMap.get(DcMotor.class,"topLoad");
        launcher = hardwareMap.get(DcMotor.class,"launcher");

        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);

        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        topLoad.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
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
        topLoad.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        topLoad.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

    }


    @Override
    public void loop() {

        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x * 1.1;
        double rx = gamepad1.right_stick_x;

        telemetry.addData("left x", gamepad1.left_stick_x);
        telemetry.addData("left y", -gamepad1.left_stick_y);
        telemetry.addData("right x", gamepad1.right_stick_x);
        telemetry.addData("right y", -gamepad1.right_stick_y);

        telemetry.addData("a", gamepad1.a);
        telemetry.addData("b", gamepad1.b);

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        double leftBackPower = (y - x + rx) / denominator;
        double leftFrontPower=  (y + x + rx) / denominator;
        double rightBackPower = (y + x - rx) / denominator;
        double rightFrontPower = (y - x - rx) / denominator;

        leftBack.setPower(leftBackPower);
        leftFront.setPower(leftFrontPower);
        rightBack.setPower(rightBackPower);
        rightFront.setPower(rightFrontPower);

        if (gamepad1.left_trigger_pressed) {

            intake.setPower(0.5);
            topLoad.setPower(1);

        } else {

            intake.setPower(0);
            topLoad.setPower(0);

        }

        if (gamepad1.right_trigger_pressed) {

            launcher.setPower(0.5);

        } else {

            launcher.setPower(0);

            if (gamepad1.right_bumper) {

             launcher.setPower(-0.5);
             intake.setPower(-0.5);
             topLoad.setPower(-0.5);

            } else {

                launcher.setPower(0);

            }

        }

    }
}
