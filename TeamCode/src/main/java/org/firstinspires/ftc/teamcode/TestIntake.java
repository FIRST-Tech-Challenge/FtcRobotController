package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp
public class TestIntake extends OpMode {
    DcMotor rightBack,rightFront,leftBack,leftFront,launcher,intake,topLoad;

    @Override
    public void init() {
        //Get hardware mapping for the motors
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        leftFront = hardwareMap.get(DcMotor.class,"leftFront");
        launcher = hardwareMap.get(DcMotor.class, "launcher");
        intake = hardwareMap.get(DcMotor.class, "intake");
        topLoad = hardwareMap.get(DcMotor.class,"topLoad");

        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        leftFront.setDirection((DcMotorSimple.Direction.REVERSE));

        intake.setPower(0.75);
        topLoad.setPower(1);

        leftBack.setPower(0.5);
        leftFront.setPower(0.5);
        rightBack.setPower(0.5);
        rightFront.setPower(0.5);

        sleep(1_000);

        intake.setPower(0);
        topLoad.setPower(0);
        leftBack.setPower(0);
        leftFront.setPower(0);
        rightBack.setPower(0);
        rightFront.setPower(0);

    }

    @Override
    public void loop() {



    }

    public final void sleep(long milliseconds) {
        try {
            Thread.sleep(milliseconds);
        } catch(InterruptedException e){
            Thread.currentThread().interrupt();
        }
    }
}
