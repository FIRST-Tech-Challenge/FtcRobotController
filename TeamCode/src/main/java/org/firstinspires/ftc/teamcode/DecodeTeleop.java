package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.RoRobot.DriveParameters;



@TeleOp(name = "Decode Teleop", group = "AAFirst Group")

public class DecodeTeleop extends LinearOpMode {
	public RoRobot robot = new RoRobot();
	
	////////////////////////////////////
	// State info
	////////////////////////////////////

	public double flapperPower = 0;
	public boolean intakeAutoIn = false;
	
	public double driveMultiplier = robot.LIFT_DOWN_MULTIPLIER;

	public enum GateState {
		BASE,
		WAIT_FOR_GATE,
		WAIT_FOR_KICKER,
	}
	GateState gateState = GateState.BASE;

	public double time_when_pressed = 0;
	
	//DriveParameters slowForward = robot.getDriveParametersForSlowForward();
	//DriveParameters mediumForward = robot.getDriveParametersForMediumForward();
	//DriveParameters fastForward = robot.getDriveParametersForFastForward();
	//DriveParameters turboForward = robot.getDriveParametersForTurbo();
	//RoPose targetGoal = RoPose.RoPoseD(20.4,12.1,56);
	
	@Override
	public void runOpMode() throws InterruptedException {
		robot.initializeTeleOp(hardwareMap, (LinearOpMode)this);

	  
		////////////////////////////////////
		// OPMODE: Start
		////////////////////////////////////

		waitForStart();		
		robot.flywheelOn(); 
		driveMultiplier = robot.LIFT_DOWN_MULTIPLIER;
		//robot.parkingStickUp();
		robot.liftDown();

	
		while (opModeIsActive()) {
			myLoop();
		}
	}
	
	
	////////////////////////////////////
	// OPMODE: loop
	////////////////////////////////////


	public void myLoop() {
		telemetry.addLine("Right trigger for intake");
		telemetry.addLine("Left trigger for reverse intake");
		telemetry.addLine("Right bumper to stop intake");

		////////////////////////////////////
		// Intake

		if (gamepad1.right_trigger > 0.5 || gamepad2.right_trigger > 0.5) {
			// Intake is locked in the forward position
			flapperPower = 1;
			intakeAutoIn = true;
			gamepad1.stopRumble();
		}
		if (gamepad1.left_trigger > 0.3||gamepad2.left_trigger > 0.3){
			// Intake is now controlled by the left trigger
			intakeAutoIn = false;
			gamepad1.rumble(1.0, 1.0, Gamepad.RUMBLE_DURATION_CONTINUOUS);
		}
		if (intakeAutoIn == false) {
			// Intake power equals how much left trigger is pressed down
			flapperPower = Math.max(gamepad1.left_trigger,gamepad2.left_trigger)*(-0.8);
		}
		
		robot.intakeSetPower(flapperPower);

		////////////////////////////////////
		// Flywheel On/Off

		if (gamepad1.dpad_down) {
			robot.liftUp();
			driveMultiplier = robot.LIFT_UP_MULTIPLIER;

		}
		if (gamepad1.dpad_up) {
			robot.liftDown();
			driveMultiplier = robot.LIFT_DOWN_MULTIPLIER;

		}
		
		
		if (gamepad1.dpad_right) {
			driveMultiplier = robot.PARKING_SLOW_MULTIPLIER;
		}
		
		if (gamepad1.dpad_left) {
			driveMultiplier = robot.LIFT_DOWN_MULTIPLIER;
		}
		////////////////////////////////////
		// Shooting Process
		
		/*
		if (gateState == GateState.BASE) {
			if (gamepad1.rightBumperWasPressed()) {
				//Now we will transition to the next state
				time_when_pressed = getRuntime();
				robot.gateOpen();
				gateState = GateState.WAIT_FOR_GATE;
			}
		} else if (gateState == GateState.WAIT_FOR_GATE) {
			if (getRuntime() > time_when_pressed + robot.GATE_CLOSE_DELAY) {
				robot.gateClose();
				robot.kickerUp();
				gateState = GateState.WAIT_FOR_KICKER;
			}
		} else if (gateState == GateState.WAIT_FOR_KICKER) {
			if (getRuntime() > time_when_pressed + robot.KICKER_CLOSE_DELAY) {
				robot.kickerDown();
				gateState = GateState.BASE;
			}
		}
		*/
		
		if (gamepad1.right_bumper) {
			robot.flywheelSetPower(0.56);
   
			robot.gateOpen();
			robot.kickerUp();
		}
		
		if (gamepad1.rightBumperWasReleased()) {

			robot.gateClose();
			robot.kickerDown();
			robot.flywheelSetPower(0.55);

		}
		
		double turningPower = -gamepad1.right_stick_x * driveMultiplier;
		double minPower = 0.2;
		double minAngle = 1;
		double angleMultiplier = 0.05;
		
		if (gamepad1.right_stick_button) {
			robot.updatePose();
			robot.reportPositionDataWithoutUpdate();
			double deltaHeading = robot.deltaHeadingToFaceTargetD(robot.targetX, robot.targetY);
			telemetry.addData("Delta Heading", deltaHeading);

			double absDeltaHeading = Math.abs(deltaHeading);
			double signDeltaHeading = Math.signum(deltaHeading);
			if (absDeltaHeading > minAngle) {
				turningPower = minPower + angleMultiplier * absDeltaHeading;
			} else {
				turningPower = 0;
			}
			turningPower = Range.clip (turningPower * signDeltaHeading, -1.0, 1.0);
		}
		
		// Driving
		drive(-gamepad1.left_stick_y * driveMultiplier, 
				-gamepad1.left_stick_x * driveMultiplier, 
				turningPower,
				gamepad1.left_stick_button); 
		
		//if (gamepad1.y && !robot.poseEst.isWithin(targetGoal, 4)){
		//	robot.strafeToPoseAndStopD(20.4,12.1,56, slowForward);
		//}
		telemetry.update();

	}

	// Thanks to FTC16072 for sharing this code!!
	public void drive(double forward, double left, double rotateccw, boolean turbo) {
		
		double maxSpeed = (turbo) ? 1.0 : 0.55;
		robot.strafeDrive(forward*maxSpeed, left*maxSpeed, rotateccw*maxSpeed);
		telemetry.addData("Turbo:", turbo);
	}
}
