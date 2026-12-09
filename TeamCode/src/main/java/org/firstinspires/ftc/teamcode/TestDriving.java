package org.firstinspiresm.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp
public class TestDriving extends OpMode {
   // GoBildaPinpointDriver pinpoint;
    ElapsedTime loop = new ElapsedTime();
    CRServo backLeftLoad, frontLeftLoad, backRightLoad, frontRightLoad;
    Servo lifter;
    DcMotor leftBack,leftFront,rightBack,rightFront,intake, secondIntake,launcher;

    private double launcherSpeed = 0.5;
    private boolean lastDpadUp = false;

     private Gamepad driverGamePad = gamepad1;
     private Gamepad shooterGamepad = gamepad2;

     boolean startedTele = false;

    @Override
    public void init() {
    /*    pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(0,0, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();*/
        loop.reset();

        //Tells the motor variables what to give information to
        leftBack = hardwareMap.get(DcMotor.class,"leftBack");
        leftFront = hardwareMap.get(DcMotor.class,"leftFront");
        rightBack = hardwareMap.get(DcMotor.class,"rightBack");
        rightFront = hardwareMap.get(DcMotor.class,"rightFront");
        intake = hardwareMap.get(DcMotor.class,"intake");
        secondIntake = hardwareMap.get(DcMotor.class,"topLoad");
        launcher = hardwareMap.get(DcMotor.class,"launcher");

        //Tells the servo variables what to give information to
        lifter = hardwareMap.get(Servo.class,"lifter");
        backLeftLoad = hardwareMap.get(CRServo.class,"backLeftLoad");
        frontLeftLoad = hardwareMap.get(CRServo.class,"frontLeftLoad");
        backRightLoad = hardwareMap.get(CRServo.class,"backRightLoad");
        frontRightLoad = hardwareMap.get(CRServo.class,"frontRightLoad");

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

    }


    @Override
    public void loop() {

        loop.reset();
        //telemetry.addData("Loop Time:", loop.milliseconds());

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

        boolean dpadUp = gamepad2.dpad_up;

        if (dpadUp && !lastDpadUp) {
            telemetry.addData("dpad "," up");
            launcherSpeed += 0.25;

            if (launcherSpeed > 1.0) {
                launcherSpeed = 0.5;
            }
        }

       // lastDpadUp = dpadUp;

        if (gamepad1.left_trigger_pressed) {
            intake.setPower(1);
            secondIntake.setPower(1);
        } else {
            intake.setPower(0);
            secondIntake.setPower(0);
        }



        if (gamepad1.right_trigger_pressed) {
            intake.setPower(-1);
            secondIntake.setPower(-1);
        }


        if(gamepad2.right_trigger_pressed) {
            launcher.setPower(0.65);
            backRightLoad.setPower(-1);
            backLeftLoad.setPower(1);
            frontRightLoad.setPower(-1);
            frontLeftLoad.setPower(1);
        } else {
             launcher.setPower(0);
            backRightLoad.setPower(0);
            backLeftLoad.setPower(0);
            frontRightLoad.setPower(0);
            frontLeftLoad.setPower(0);
        }

        if (gamepad2.left_trigger_pressed) {
            lifter.setPosition(0);
        } else {
            lifter.setPosition(1.5);
        }

        if (gamepad1.a) {
            intake.setPower(1);
        }

        if (gamepad1.b) {
            secondIntake.setPower(1);
        }

       // pinpoint.update();
       // telemetry.addData("Position:", pinpoint.getPosition().toString());
        telemetry.update();
    }

}


