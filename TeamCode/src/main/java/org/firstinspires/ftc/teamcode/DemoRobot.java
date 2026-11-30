package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import java.util.ArrayList;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import android.util.Log;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

////////////////////////////
//
// NOTE: In this file, vDiff = vR - vL, so positive vDiff means turning to the left.
// Turning to the left means increasing the angle in the standard x/y coordinate system.
//
// NOTE: There are two valid ways to install mecanum wheels.  If the mecanum driving 
//	   isn't working try toggling the value of IS_MECANUM_XDRIVE
// 
////////////////////////////


public class DemoRobot {

	////////////////////////////////////
	// Hardware interface
	////////////////////////////////////

	public DcMotor frontLeft = null;
	public DcMotor backLeft = null;
	public DcMotor backRight = null;
	public DcMotor frontRight = null;


	public DcMotor intake = null;
	


	////////////////////////////////////
	// Important Constants
	////////////////////////////////////




	// adjust for weight distribution to improve strafing
	public static final double BACK_DRIVE_MULTIPLIER = 1.1;
	public static final double FRONT_DRIVE_MULTIPLIER = 1.0;

	// Which type of mecanum setup is it?
	public static final boolean IS_MECANUM_XDRIVE = true;
	
	// How do we tell when the robot is stuck?
	public static final int DRIVING_OBSTRUCTION_CYCLES = 50;
	public static final double DRIVING_OBSTRUCTION_DISTANCE = 1.0;


	////////////////////////////////////
	// State info
	////////////////////////////////////
	
	//Where to aim the robot in Decode Teleop, Set in Auto, Used in Teleop 
	public static double targetX = 72;
	public static double targetY = 72; //Defaults to red goal
	
	////////////////////////////////////
	// Robot position information
	public RoPose poseEst = RoPose.getTrivial();
	public static boolean isPoseBaseInitialized = false;
	public static RoPose poseBase = RoPose.getTrivial();
	public static double TRACK_WIDTH = 14.50; // inches
	ArrayList<RoPose> poseList = new ArrayList<RoPose>();
	public RoPose startPose = RoPose.getTrivial();

	////////////////////////////////////
	// parent opmode
	public static LinearOpMode opMode = null;

	////////////////////////////////////
	// driving parameters
	public enum DRIVE_DIRECTION {
		FORWARD,
		REVERSE
	}

	// default driving parameters:
	public static class DriveParameters {
		public double vCMax = 0.5;
		public double vDiffMax = 0.4;
		public double slowDistance = 15;
		public double slowAngleD = 10;
		public double threshold = 2;
		public double thresholdD = 2;
		public DRIVE_DIRECTION direction = DRIVE_DIRECTION.FORWARD;
	}







	////////////////////////////////////
	// UTILITY: Intake control
	////////////////////////////////////

	public void intakeOn() {
		intake.setPower(1.0);
	}

	public void intakeOff() {
		intake.setPower(0.0);
	}

	public void intakeReverse() {
		intake.setPower(-1.0);
	}
	
	public void intakeSetPower(double flapperPower) {
		intake.setPower(flapperPower);
	}



	////////////////////////////////////
	// UTILITY: Standard driving parameters
	////////////////////////////////////
	///
	/// Note: these parameters probably need to be tweaked every year

	public DriveParameters getDriveParametersForSlowForward() {
		DriveParameters slowForward = new DriveParameters();
		slowForward.vCMax = 0.25;
		slowForward.vDiffMax = 0.35;
		slowForward.slowDistance = 0;
		slowForward.threshold = 1;
		slowForward.direction = DRIVE_DIRECTION.FORWARD;
		return slowForward;
	}

	public DriveParameters getDriveParametersForMediumForward() {
		DriveParameters mediumForward = new DriveParameters();
		mediumForward.vCMax = 0.6;
		mediumForward.vDiffMax = 0.55;
		mediumForward.slowDistance = 5;
		mediumForward.threshold = 3;
		mediumForward.direction = DRIVE_DIRECTION.FORWARD;
		return mediumForward;
	}

	public DriveParameters getDriveParametersForFastForward() {
		DriveParameters fastForward = new DriveParameters();
		fastForward.vCMax = 0.7;
		fastForward.vDiffMax = 0.65;
		fastForward.slowDistance = 5;
		fastForward.threshold = 4;
		fastForward.direction = DRIVE_DIRECTION.FORWARD;
		return fastForward;
	}

	public DriveParameters getDriveParametersForTurbo() {
		DriveParameters turbo = new DriveParameters();
		turbo.vCMax = 2;
		turbo.vDiffMax = 1.5;
		turbo.slowDistance = 8;
		turbo.threshold = 6;
		turbo.direction = DRIVE_DIRECTION.FORWARD;
		return turbo;
	}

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

	public DemoRobot() {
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

	
	
	public void setBrakes() {
		frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
		backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
		frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
		backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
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

	public void initializeGeneric(HardwareMap hardwareMap, LinearOpMode parentOpMode) {

		////////////////////////////////////
		// save the parent opmode for later use

		opMode = parentOpMode;

		////////////////////////////////////
		// Initialize the motors variables

		frontLeft = getAndInitDriveMotor(hardwareMap, "frontLeft");
		backLeft = getAndInitDriveMotor(hardwareMap, "backLeft");
		frontRight = getAndInitDriveMotor(hardwareMap, "frontRight");
		backRight = getAndInitDriveMotor(hardwareMap, "backRight");

		intake = hardwareMap.get(DcMotor.class, "intake");
		
				
		
	}

	////////////////////////////////////
	// INITIALIZATION UTILITY
	////////////////////////////////////

	/*********************
	 * getAndInitDriveMotor
	 * - retrieve and initialization a drive motor
	 * .
	 * Inputs:
	 * hardwareMap - hardwareMap from the parent opMode
	 * name - name for the motor in the hardware map
	 * .
	 * Note: all drive motors are initialized in the same way
	 *********************/

	private DcMotor getAndInitDriveMotor(HardwareMap hardwareMap, String name) {
		DcMotor motor = hardwareMap.get(DcMotor.class, name);
		motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
		motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
		motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // No encoders on drive motors
		motor.setDirection(DcMotor.Direction.FORWARD);
		return motor;
	}

	////////////////////////////////////////////////////////////////////////
	// #####################################################################
	////////////////////////////////////////////////////////////////////////
	//
	// BASIC TANK DRIVE
	//
	////////////////////////////////////////////////////////////////////////
	// #####################################################################
	////////////////////////////////////////////////////////////////////////
	//
	// This is used by the higher-level modified Pure Pursuit functions
	// IMPORTANT: This is also used for turning!
	//
	////////////////////////////////////

	/*********************
	 * setLeftRightDrivePower
	 * - set the left and right motor powers
	 * .
	 * Inputs:
	 * leftPower - requested forward velocity on left side of the robot
	 * rightPower - requested forward velocity on left side of the robot
	 * .
	 * Note: This function checks to see if either "power" is outside
	 * the standard FTC range of (-1,1). If so, then it *scales*
	 * the velocities so that the bigger one is still in range. If
	 * you just *clipped* the velocities, then the ratio between
	 * left and right powers would change, and that would change the
	 * rate of turning!
	 *********************/
	public void setLeftRightDrivePower(double leftPower, double rightPower) {
		// find max absolute value if it is over 1.0
		double maxAbsoluteValue = 1.0;
		maxAbsoluteValue = Math.max(maxAbsoluteValue, Math.abs(leftPower));
		maxAbsoluteValue = Math.max(maxAbsoluteValue, Math.abs(rightPower));

		// scale down
		leftPower /= maxAbsoluteValue;
		rightPower /= maxAbsoluteValue;

		// set power levels
		frontLeft.setPower(leftPower);
		backLeft.setPower(leftPower);
		backRight.setPower(rightPower);
		frontRight.setPower(rightPower);
	}

	/*********************
	 * setForwardTurnDrivePower
	 * - set the average forward power and the right/left power difference
	 * .
	 * Inputs:
	 * vC - requested forward velocity at center of robot
	 * vDiff - requested velocity difference between the two wheels 
	 *		 = vR-vL: positive means turning left / pos angle / counter-clockwise
	 *********************/
	public void setForwardTurnDrivePower(double vC, double vDiff) {
		double vR = vC + (vDiff / 2);
		double vL = vC - (vDiff / 2);
		setLeftRightDrivePower(vL, vR);
	}

	////////////////////////////////////////////////////////////////////////
	// #####################################################################
	////////////////////////////////////////////////////////////////////////
	//
	// BASIC MECANUM DRIVE
	//
	////////////////////////////////////////////////////////////////////////
	// #####################################################################
	////////////////////////////////////////////////////////////////////////
	//
	// This is used in all the "strafe" functions
	//
	////////////////////////////////////

	/*********************
	 * strafeDrive
	 * - set the drive motors according to standard mecanum inputs
	 * .
	 * Inputs:
	 * forward - average forward speed (positive = forward)
	 * left - average left/right strafing speed (positive = left)
	 * rotateccw - turning speed (positive = left) 
	 *********************/

	public void strafeDrive(double forward, double left, double rotateccw) {
	double strafeSign = (IS_MECANUM_XDRIVE) ? 1.0 : -1.0;
		double backLeftPower   =  forward - rotateccw + left*strafeSign;
		double backRightPower  =  forward + rotateccw - left*strafeSign;
		double frontLeftPower  =  forward - rotateccw - left*strafeSign;
		double frontRightPower =  forward + rotateccw + left*strafeSign;

		// adjust for weight distribution to improve strafing
		/*
		backRightPower  *= BACK_DRIVE_MULTIPLIER;
		backLeftPower   *= BACK_DRIVE_MULTIPLIER;
		frontRightPower *= FRONT_DRIVE_MULTIPLIER;
		frontLeftPower  *= FRONT_DRIVE_MULTIPLIER;
*/
		// find max absolute value if it is over 1.0
		double maxAbsoluteValue = 1.0;
		maxAbsoluteValue = Math.max(maxAbsoluteValue, Math.abs(backLeftPower));
		maxAbsoluteValue = Math.max(maxAbsoluteValue, Math.abs(backRightPower));
		maxAbsoluteValue = Math.max(maxAbsoluteValue, Math.abs(frontLeftPower));
		maxAbsoluteValue = Math.max(maxAbsoluteValue, Math.abs(frontRightPower));

		// scale down so that maxAbsoluteValue becomes 1.0
		double multiplier = 1.0 / maxAbsoluteValue;
		backLeft.setPower(backLeftPower * multiplier);
		backRight.setPower(backRightPower * multiplier);
		frontLeft.setPower(frontLeftPower * multiplier);
		frontRight.setPower(frontRightPower * multiplier);
	}
}