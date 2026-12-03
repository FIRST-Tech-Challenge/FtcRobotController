package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RoRobot;

public class Spindexer {
    /// ////////////////////////////////
    /// my parent
    /// ////////////////////////////////
    public RoRobot robot = null;

    /// ////////////////////////////////
    /// hardware I manage
    /// ////////////////////////////////
    CRServo splineFrontSpindexer = null;
    CRServo splineBackSpindexer = null;

    /// ////////////////////////////////
    /// hardware I use but don't manage
    /// ////////////////////////////////
    DcMotor spindexerEncoder = null;

    /// ////////////////////////////////
    /// CONSTANTS
    /// ////////////////////////////////
    static final int SPINDEXER_TICKS_PER_QUARTER_TURN = 1844;
    static final double SPINDEXER_FORWARD_POWER = -0.75;
    static final double SPINDEXER_BACKWARD_POWER = 0.75;
    static final double SPINDEXER_INTAKE_POWER = 0.1;

    public Spindexer(RoRobot myRobot, DcMotor spindexerEncoderMotor) {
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


    /*********************
     * getCurrentPosition
     * - get the spindexer position
     * - measured in terms of spindexer slots (4 per rotation)
     *********************/
    public double getCurrentPosition() {
        double ticks = spindexerEncoder.getCurrentPosition();
        return ticks / SPINDEXER_TICKS_PER_QUARTER_TURN;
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

    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////

    ////////////////////////////////////
    // ADVANCE SPINDEXER TO A SPECIFIC POSITION
    ////////////////////////////////////

    /*********************
     * toTargetPosition
     * - turn spindexer to a given position
     * .
     * Inputs:
     * targetPos - turn spindexer to this position (in quarter turns)
     *             (default = false)
     *********************/
    public void toTargetPosition(double targetPos, boolean requireTrigger) {
        double timeout = robot.runtime.seconds() + 0.5;
        if (getCurrentPosition() < targetPos) {
            forward();
            while (robot.opMode.opModeIsActive() && robot.runtime.seconds() <= timeout) {
                if (requireTrigger && robot.opMode.gamepad1.right_trigger < 0.5) break;
                if (getCurrentPosition() > targetPos) break;
            }
        } else {
            backward();
            while (robot.opMode.opModeIsActive() && robot.runtime.seconds() <= timeout) {
                if (requireTrigger && robot.opMode.gamepad1.right_trigger < 0.5) break;
                if (getCurrentPosition() > targetPos) break;
            }
        }
        off();
    }

    public void toTargetPosition(double targetPos) {
        toTargetPosition(targetPos, false);
    }

    /*********************
     * toIntegralRelativePosition
     * - turn spindexer to an integer position relative to current position
     * .
     * Inputs:
     * intRelativePos - 0 = prev, 1 = next, count up or down from there 
     *********************/
    public void toIntegralRelativePosition(int intRelativePos, boolean requireTrigger) {
        double currentPos = getCurrentPosition();
        double targetPos = Math.floor(currentPos) + intRelativePos;
        toTargetPosition(targetPos, requireTrigger);
    }

    public void toIntegralRelativePosition(int intRelativePos) {
        toIntegralRelativePosition(intRelativePos, false);
    }

    /*********************
     * spindexerToNextPosition
     * - turn spindexer to next integer position
     *********************/
    public void toNextPosition(boolean requireTrigger) {
        toIntegralRelativePosition(1, requireTrigger);
    }

    public void toNextPosition() {
        toNextPosition(false);
    }

    /*********************
     * spindexerToPreviousPosition
     * - turn spindexer to previous integer position
     *********************/
    public void toPreviousPosition(boolean requireTrigger) {
        toIntegralRelativePosition(0, requireTrigger);
    }
    public void toPreviousPosition() {
        toPreviousPosition(false);
    }

}