package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;


public class RoRobot {

    ////////////////////////////////////
    // parent opmode
    ////////////////////////////////////
    public LinearOpMode opMode = null;

    ////////////////////////////////////
    // Hardware interface
    ////////////////////////////////////
    public HardwareMap hardwareMap = null;

    Drivetrain drivetrain = null;




    ////////////////////////////////////
    // Important Constants
    ////////////////////////////////////

    public static boolean isAutoRed = true;


    ////////////////////////////////////////////////////////////////////////
    // #####################################################################
    ////////////////////////////////////////////////////////////////////////
    //
    // Constructor
    //
    ////////////////////////////////////////////////////////////////////////
    // #####################################################################
    ////////////////////////////////////////////////////////////////////////
    //
    // Android Studio was complaining about there being no constructor.
    // So now there is a constructor, but it does nothing.
    //
    ////////////////////////////////////


    public RoRobot() {
        // do nothing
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
     * - initialization for auto opmodes
     * .
     * Inputs:
     * hardwareMap - hardwareMap from the parent opMode
     * opMode - parent opMode
     *********************/


    public void initializeAuto(HardwareMap hardwareMap, LinearOpMode opMode) {
        initializeGeneric(hardwareMap, opMode);

        drivetrain.initializeOdoPosition();
        opMode.sleep(500);

        drivetrain.brakingOff();
        // TODO: set up the other subsystems
    }

    public void initializeAutoNotOdo(HardwareMap hardwareMap, LinearOpMode opMode) {
        initializeGeneric(hardwareMap, opMode);
        drivetrain.brakingOff();
        // TODO: set up the other subsystems
    }




    /*********************
     * initializeTeleOp
     * - initialization for teleop opmodes
     * .
     * Inputs:
     * hardwareMap - hardwareMap from the parent opMode
     * opMode - parent opMode
     *********************/
    public void initializeTeleOp(HardwareMap hardwareMap, LinearOpMode opMode) {
        initializeGeneric(hardwareMap, opMode);
    }


    /*********************
     * initializeGeneric
     * - Generic initialization for all opmodes
     * .
     * Inputs:
     * hardwareMap - hardwareMap from the parent opMode
     * opMode - parent opMode
     *********************/
    public void initializeGeneric(HardwareMap myHardwareMap, LinearOpMode parentOpMode) {
        ////////////////////////////////////
        // save the parent opmode for later use

        hardwareMap = myHardwareMap;
        opMode = parentOpMode;

        ////////////////////////////////////
        // set up the subsystems used in all opmodes
        drivetrain = new Drivetrain(this);
        // TODO: set up the other subsystems

    }






}

