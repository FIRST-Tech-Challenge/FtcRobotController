package org.firstinspires.ftc.teamcode.Autos;


import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;


@Autonomous(name = "MoveParkLeft", group = "")
public class MoveParkLeft extends LinearOpMode{

    public DcMotor leftBack, leftFront, rightBack, rightFront;

    @Override
    public void runOpMode () {
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);




        waitForStart();
telemetry.addData("abcd","xyz");


        while (opModeIsActive()) {

            // Drive forward for 0.5 seconds
            leftFront.setPower(0.5);
            rightFront.setPower(0.5);
            leftBack.setPower(0.5);
            rightBack.setPower(0.5);

            sleep(500);




            // Turn left for 0.5 seconds
            leftFront.setPower(-0.5);
            rightFront.setPower(0.5);
            leftBack.setPower(-0.5);
            rightBack.setPower(0.5);
            sleep(290);

            // Back
            leftFront.setPower(-0.5);
            rightFront.setPower(-0.5);
            leftBack.setPower(-0.5);
            rightBack.setPower(-0.5);
            sleep(240);

            // Stop
            leftFront.setPower(0);
            rightFront.setPower(0);
            leftBack.setPower(0);
            rightBack.setPower(0);

            break;
        }

    }

}
