package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Spindexer;


public class RoRobot {

    ////////////////////////////////////
    // parent opmode
    /// /////////////////////////////////
    public LinearOpMode opMode = null;

    ////////////////////////////////////
    // Hardware interface
    /// /////////////////////////////////
    public HardwareMap hardwareMap = null;

    public Drivetrain drivetrain = null;
    public Intake intake = null;
    public Shooter shooter = null;
    public Spindexer spindexer = null;

    ////////////////////////////////////
    // Other components
    /// /////////////////////////////////
    public ElapsedTime runtime = new ElapsedTime();



    ////////////////////////////////////
    // Important Constants
    /// /////////////////////////////////

    public static boolean isAutoRed = true;


    ////////////////////////////////////////////////////////////////////////
    // #####################################################################
    ////////////////////////////////////////////////////////////////////////
    //
    // Constructor
    //
    ////////////////////////////////////////////////////////////////////////
    // #####################################################################

    /// /////////////////////////////////////////////////////////////////////
    public RoRobot(HardwareMap myHardwareMap, LinearOpMode parentOpMode) {
        hardwareMap = myHardwareMap;
        opMode = parentOpMode;
        drivetrain = new Drivetrain(this);
        spindexer = new Spindexer(this, drivetrain.frontLeft);
        shooter = new Shooter(this, spindexer);
        intake = new Intake(this, spindexer);
    }


    ////////////////////////////////////////////////////////////////////////
    // #####################################################################
    ////////////////////////////////////////////////////////////////////////
    //
    // Robot Initialization
    //
    ////////////////////////////////////////////////////////////////////////
    // #####################################################################
    ////////////////////////////////////////////////////////////////////////
    //
    // Call ONE of the initializers exactly ONCE at the beginning of the opmode.
    // Note: Must be a LinearOpMode
    //
    ////////////////////////////////////


    /*********************
     * initializeAuto
     * - extra initialization needed for auto opmodes
     * .
     * Inputs:
     * hardwareMap - hardwareMap from the parent opMode
     * opMode - parent opMode
     *********************/


    public void initializeAuto() {
        drivetrain.initializeOdoPosition();
        opMode.sleep(500);

        drivetrain.brakingOff();
    }

    public void initializeAutoNotOdo() {
        drivetrain.brakingOff();
    }


    /*********************
     * initializeTeleOp
     * - initialization for teleop opmodes
     * .
     * Inputs:
     * hardwareMap - hardwareMap from the parent opMode
     * opMode - parent opMode
     *********************/
    public void initializeTeleOp() {
        // no extra initialization needed so far
    }

}
