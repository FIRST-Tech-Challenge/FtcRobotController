package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "ShootandParkLeft", group = "")
public class ShootAndParkLeft extends LinearOpMode{
    ElapsedTime loop = new ElapsedTime();

    public DcMotor leftBack, leftFront, rightBack, rightFront;

    private Servo lifter;

    private DcMotor launcher;

    private DcMotor intake;

    private DcMotor secondIntake;

    @Override
    public void runOpMode() {

        getHardwareMap();

        waitForStart();

        launcher.setPower(0.55);

        loop.reset();

        //waiting for launcher to pickup speed
        pauseForSeconds(2);

        launcher.setPower(0.5);
        lifter.setPosition(0);

        loop.reset();

        //waiting for pollen to be launched
        pauseForSeconds(3);

        lifter.setPosition(1.5);

        //waiting for lifter to drop
        pauseForSeconds(3);

        secondIntake.setPower(0.7);

        //waiting for ball to be fed into lifter
        pauseForSeconds(3);

        lifter.setPosition(0);

        //waiting for pollen to be launched
        pauseForSeconds(2);

        lifter.setPosition(1.5);

        //waiting for lifter to drop
        pauseForSeconds(3);

        intake.setPower(1);

        //waiting for third pollen to be fed into lifter
        pauseForSeconds(3);

        launcher.setPower(0.48);
        lifter.setPosition(0);

        //waiting for pollen to be launched
        pauseForSeconds(2);

        //turns off power to intakes and launched, lowers lifter
        lifter.setPosition(1.5);
        intake.setPower(0);
        secondIntake.setPower(0);
        launcher.setPower(0);


        leftBack.setPower(-0.5);
        leftFront.setPower(-0.5);
        rightBack.setPower(0.5);
        rightFront.setPower(0.5);

        loop.reset();


        pauseForSeconds(.13);

        leftBack.setPower(0);
        leftFront.setPower(0);
        rightBack.setPower(0);
        rightFront.setPower(0);

        leftBack.setPower(0.5);
        leftFront.setPower(0.5);
        rightBack.setPower(0.5);
        rightFront.setPower(0.5);


        loop.reset();

        pauseForSeconds(0.25);

        leftBack.setPower(0.5);
        leftFront.setPower(-0.5);
        rightBack.setPower(-0.5);
        rightFront.setPower(0.5);

        loop.reset();

        //wait for robot to get into loading zone
        pauseForSeconds(1.4);

        leftBack.setPower(0);
        leftFront.setPower(0);
        rightBack.setPower(0);
        rightFront.setPower(0);

        leftBack.setPower(0.5);
        leftFront.setPower(0.5);
        rightBack.setPower(0.5);
        rightFront.setPower(0.5);


        loop.reset();

        pauseForSeconds(3.1);

        leftBack.setPower(0.5);
        leftFront.setPower(-0.5);
        rightBack.setPower(-0.5);
        rightFront.setPower(0.5);

        loop.reset();

        pauseForSeconds(0.27);

        leftBack.setPower(0);
        leftFront.setPower(0);
        rightBack.setPower(0);
        rightFront.setPower(0);

    }

    private void getHardwareMap() {
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        launcher = hardwareMap.get(DcMotor.class,"launcher");
        intake = hardwareMap.get(DcMotor.class,"intake");
        secondIntake = hardwareMap.get(DcMotor.class,"topLoad");
        lifter = hardwareMap.get(Servo.class,"lifter");


        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);

    }

    private void pauseForSeconds(double x) {
        loop.reset();
        while (loop.seconds() < x) {
            //waiting for ball to be launched
        }
    }
}
