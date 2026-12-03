package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RoRobot;

public class Intake {
    ///////////////////////////////////
    /// my parent
    ///////////////////////////////////
    public RoRobot robot = null;

    ///////////////////////////////////
    /// hardware I manage
    ///////////////////////////////////
    DcMotor frontIntake = null;
    DcMotor	backIntake = null;

    ///////////////////////////////////
    /// hardware I use but don't manage
    ///////////////////////////////////
    private Spindexer spindexer = null;

    ///////////////////////////////////
    /// CONSTANTS
    ///////////////////////////////////
    static final double INTAKE_POWER = 1;

    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////

    ///////////////////////////////////
    /// Constructor -- how I am initialized
    ///////////////////////////////////
    public Intake(RoRobot myRobot, Spindexer mySpindexer){
        robot = myRobot;
        spindexer = mySpindexer;

        // get motors and initialize them
        frontIntake = robot.hardwareMap.get(DcMotor.class, "frontIntake");
        backIntake = robot.hardwareMap.get(DcMotor.class, "backIntake");
    }

    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////

    ////////////////////////////////////
    // CONTROL SETTINGS
    ////////////////////////////////////

    /*********************
     * setPower
     * - set the power to both intake motors
     * .
     * Inputs:
     * frontPower - motor power
     * backPower - motor power
     *********************/
    public void setBothPowers(double frontPower, double backPower) {
        frontIntake.setPower(frontPower);
        backIntake.setPower(backPower);
    }
    public void setPowerToBoth(double power) {
        setBothPowers(power, power);
    }
    public void setPowerToFront(double power) {
        setBothPowers(power, 0);
    }
    public void setPowerToBack(double power) {
        setBothPowers(0, power);
    }

    public void off() {
        spindexer.off();
        setBothPowers(0,0);
    }

    /*********************
     * intakeGeneral
     * - Set the intake mode
     * .
     * Inputs:
     * frontMultiplier:   1 = Intake, 0 = Off, -1 = Outtake
     * frontMultiplier:   1 = Intake, 0 = Off, -1 = Outtake
     *********************/
    public void intakeGeneral(double frontMultiplier, double backMultiplier) {
        if (frontMultiplier > 0 || backMultiplier > 0) {
            // at least one side is intaking
            spindexer.intakeMode();
        } else {
            spindexer.off();
        }
        frontIntake.setPower(frontMultiplier * INTAKE_POWER);
        backIntake.setPower(backMultiplier * INTAKE_POWER);
    }
    public void intakeBoth(double multiplier) {
        intakeGeneral(multiplier, multiplier);
    }
    public void intakeFront(double multiplier) {
        intakeGeneral(multiplier, 0);
    }
    public void intakeBack(double multiplier) {
        intakeGeneral(0, multiplier);
    }


}
