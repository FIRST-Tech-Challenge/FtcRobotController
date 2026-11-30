package org.firstinspires.ftc.teamcode.Components;


import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Intake {

    DcMotorEx intake;

    public Servo lServo;
    public Servo rServo;

    public String barPosition = "up";

    Gamepad gamepad;

    public Intake(HardwareMap hw, Gamepad gm)
    {
        intake = hw.get(DcMotorEx.class, "intake");
        lServo = hw.get(Servo.class, "lIntakeLink");
        rServo = hw.get(Servo.class, "rIntakeLink");

        gamepad = gm;

        lServo.setPosition(0.0);
        rServo.setPosition(180.0);
    }

    public void update()
    {
        intake.setPower(gamepad.right_trigger-gamepad.left_trigger);

        if(gamepad.dpad_up)
        {
            barPosition = "up";
        }
        else if(gamepad.dpad_down)
        {
            barPosition = "down";
        }
        else if(gamepad.dpad_right)
        {
            barPosition = "mid";
        }

        switch(barPosition)
        {
            case "up":
                lServo.setPosition(0.0);
                rServo.setPosition(180.0);
                break;
            case "down":
                lServo.setPosition((110.0/180.0));
                rServo.setPosition(180.0-(110.0/180.0));
                break;
            case "mid":
                break;


        }

        if(gamepad.a)
        {
            lServo.setPosition(1.0);
            rServo.setPosition(0.0);
        }
        else {
            lServo.setPosition(0.0);
            rServo.setPosition(1.0);
        }


    }

}
