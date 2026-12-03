package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RoRobot;

public class Spindexer {
    ///////////////////////////////////
    /// my parent
    ///////////////////////////////////
    public RoRobot robot = null;

    ///////////////////////////////////
    /// hardware I manage
    ///////////////////////////////////
    CRServo splineFrontSpindexer = null;
    CRServo splineBackSpindexer = null;

    ///////////////////////////////////
    /// hardware I use but don't manage
    ///////////////////////////////////
    DcMotor spindexerEncoder = null;

    ///////////////////////////////////
    /// CONSTANTS
    ///////////////////////////////////
    static final int SPINDEXER_TICKS_PER_QUARTER_TURN = 1844;
    static final double SPINDEXER_FORWARD_POWER = -0.75;
    static final double SPINDEXER_BACKWARD_POWER = 0.75;
    static final double SPINDEXER_INTAKE_POWER = 0.1;

    public Spindexer(RoRobot myRobot, DcMotor spindexerEncoderMotor){
        robot = myRobot;
        // get servos and initialize them
        splineFrontSpindexer = robot.hardwareMap.get(CRServo.class, "SplineFrontSpindexer");
        splineBackSpindexer = robot.hardwareMap.get(CRServo.class, "SplineBackSpindexer");
        /// The encoder is plugged into a drive motor encode slot.
        /// The driver motor is controlled by the robot.drivetrain -- DON'T MESS WITH IT!!
        /// * Calling spindexerEncoder.getCurrentPosition() is OK.
        /// * robot.drivetrain.resetAllEncoders() can be called during initialization.
        /// ... but that's about it
        spindexerEncoder = spindexerEncoderMotor;
    }

    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////

    ////////////////////////////////////
    // ENCODER
    ////////////////////////////////////

    public int getCurrentPosition() {
        return spindexerEncoder.getCurrentPosition();
    }

    public void resetEncoder() {
        robot.drivetrain.resetAllEncoders();
    }

    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////

    ////////////////////////////////////
    // BASIC POWER COMMANDS
    ////////////////////////////////////

    /*********************
     * setPower
     * - set the power to both spindexer servos
     * .
     * Inputs:
     * power - CRServo power
     *********************/
    private void setPower(double power) {
        splineFrontSpindexer.setPower(power);
        splineFrontSpindexer.setPower(power);
    }

    /*********************
     * Off
     * - turn the spindexer off
     *********************/
    public void off() {
        setPower(0);
    }

    /*********************
     * Forward
     * - start turning the spindexer forward (into the shooter)
     *********************/
    public void forward() {
        setPower(SPINDEXER_FORWARD_POWER);
    }

    /*********************
     * Backward
     * - start turning the spindexer backward (away from shooter)
     *********************/
    public void backward() {
        setPower(SPINDEXER_BACKWARD_POWER);
    }

    /*********************
     * intakeMode
     * - start turning the spindexer backward slowly
     *********************/
    public void intakeMode() {
        setPower(SPINDEXER_INTAKE_POWER);
    }

}
