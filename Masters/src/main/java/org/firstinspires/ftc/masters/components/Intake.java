package org.firstinspires.ftc.masters.components;


import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Intake {
    //Set init
    Init init;

    //Set outake
    Outake outake;

    //Set telemetry
    Telemetry telemetry;

    //Set up timer system
    ElapsedTime elapsedTime = null;

    //declare intake states : on, and reverse (booleans)
    boolean intakeOn = false;
    boolean intakeReverse = false;

    //declare intake
    public Intake(Init init, Outake outake) {

        this.init= init;
        this.outake = outake;
    }
    //functions for intake states : On, Off, and Reverse
    public void intakeOn() {
        init.getIntakeMotor().setPower(0.7);
        intakeOn = true;
        intakeReverse = false;
    }

    public void intakeOff() {
        init.getIntakeMotor().setPower(0);
        intakeOn = false;
        intakeReverse = false;
    }

    public void intakeReverse() {
        init.getIntakeMotor().setPower(-0.6);
        intakeOn = false;
        intakeReverse = true;

    }

    //functions for the intake arm: Down, and Up
    public void armDown() {
        init.getFlowerLeftServo().setPosition(0.6);
        init.getFlowerRightServo().setPosition(0.35);
    }
    public void armUp() {
        init.getFlowerRightServo().setPosition(0.95);
        init.getFlowerLeftServo().setPosition(0);
    }


}