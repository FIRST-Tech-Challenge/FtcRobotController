package org.firstinspires.ftc.teamcode.Components;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Outtake {

    DcMotorEx trans;

    Gamepad gamepad;

    DcMotorEx bigLaunch;
    DcMotorEx smallLaunch;

    Servo bigBallServo;
    Servo smallBallServo;

    public Outtake(HardwareMap hw, Gamepad gm)
    {
        trans = hw.get(DcMotorEx.class, "transfer");
        bigBallServo = hw.get(Servo.class, "bigBall");
        smallBallServo = hw.get(Servo.class, "smallBall");

        bigLaunch = hw.get(DcMotorEx.class, "bigLaunch");
        smallLaunch = hw.get(DcMotorEx.class, "smallLaunch");



        gamepad = gm;
    }

    public void update()
    {

        if(gamepad.right_bumper)
        {
            trans.setPower(0.9);
        }
        else if (gamepad.left_bumper)
        {
            trans.setPower(-0.9);
        }
        else
        {
            trans.setPower(0.0);
        }

        if(gamepad.x)
        {
            smallBallServo.setPosition(0);
            bigBallServo.setPosition(0);
        }
        else
        {
            smallBallServo.setPosition(1.0);
            bigBallServo.setPosition(1.0);
        }

        if(gamepad.y)
        {
            bigLaunch.setVelocity(-1200.0);
            smallLaunch.setVelocity(-1200.0);
        }
        else
        {
            bigLaunch.setPower(0);
            smallLaunch.setPower(0);
        }

        if(gamepad.b)
        {
            bigLaunch.setPower(-0.9);
            smallLaunch.setPower(-0.9);
        }

    }

}
