package org.firstinspires.ftc.teamcode;


import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;


@Autonomous(name = "Left", group = "")
public class Left extends LinearOpMode{
    private DcMotor LeftBack;
    private DcMotor RightBack;
    private DcMotor LeftFront;
    private DcMotor RightFront;

    @Override
    public void runOpMode () {
        LeftBack = hardwareMap.get(DcMotor.class, "leftBack");
        RightBack = hardwareMap.get(DcMotor.class, "rightBack");
        LeftFront = hardwareMap.get(DcMotor.class, "leftFront");
        RightFront = hardwareMap.get(DcMotor.class, "rightFront");

        LeftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        LeftBack.setDirection(DcMotorSimple.Direction.REVERSE);




        waitForStart();



        while (opModeIsActive()) {

            // Drive forward for 0.5 seconds
            LeftFront.setPower(0.5);
            RightFront.setPower(0.5);
            LeftBack.setPower(0.5);
            RightBack.setPower(0.5);

            sleep(500);




            // Turn left for 0.5 seconds
            LeftFront.setPower(-0.5);
            RightFront.setPower(0.5);
            LeftBack.setPower(-0.5);
            RightBack.setPower(0.5);
            sleep(290);

            // Back
            LeftFront.setPower(-0.5);
            RightFront.setPower(-0.5);
            LeftBack.setPower(-0.5);
            RightBack.setPower(-0.5);
            sleep(235);

            // Stop
            LeftFront.setPower(0);
            RightFront.setPower(0);
            LeftBack.setPower(0);
            RightBack.setPower(0);

            break;
        }

    }

}
