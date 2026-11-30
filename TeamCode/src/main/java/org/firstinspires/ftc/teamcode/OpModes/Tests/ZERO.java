package org.firstinspires.ftc.teamcode.OpModes.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Components.Intake;

@TeleOp(name="zero")
public class ZERO extends OpMode {

    Intake intake;

    Servo lServo;
    Servo rServo;

    @Override
    public void init() {

        //intake = new Intake(hardwareMap, gamepad1);
        lServo = hardwareMap.get(Servo.class, "lIntakeLink");
        rServo = hardwareMap.get(Servo.class, "rIntakeLink");

        lServo.setPosition(0.5);
        rServo.setPosition(0.5);

    }

    @Override
    public void loop() {

        if(gamepad1.a)
        {
            lServo.setPosition(1.0);
            rServo.setPosition(0.0);
        }
        else {
            lServo.setPosition(0.0);
            rServo.setPosition(1.0);

        }

        //intake.update();


    }
}
