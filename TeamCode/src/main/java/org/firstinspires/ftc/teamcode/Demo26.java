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



@TeleOp(name = "Demo26", group = "AAFirst Group")

public class Demo26 extends LinearOpMode {
	public DemoRobot robot = new DemoRobot();
	
	////////////////////////////////////
	// State info
	////////////////////////////////////

	public double flapperPower = 0;
	public boolean intakeAutoIn = false;
	public double driveMultiplier = 0.75; //before was 1
	public double time_when_pressed = 0;
	
	@Override
	public void runOpMode() throws InterruptedException {
		robot.initializeTeleOp(hardwareMap, (LinearOpMode)this);

	  
		////////////////////////////////////
		// OPMODE: Start
		////////////////////////////////////

		waitForStart();		
	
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
		
		double intake_speed = 0.6;
		if (gamepad1.right_trigger > 0.5 || gamepad2.right_trigger > 0.5) {
			// Intake is locked in the forward position
			flapperPower = -intake_speed;
			intakeAutoIn = true;
			//gamepad1.stopRumble();
		}
		if (gamepad1.left_trigger > 0.3||gamepad2.left_trigger > 0.3){
			// Intake is now controlled by the left trigger
			flapperPower = intake_speed;
			intakeAutoIn = true;
			//gamepad1.rumble(1.0, 1.0, Gamepad.RUMBLE_DURATION_CONTINUOUS);
		}
		if (gamepad1.left_bumper || gamepad1.right_bumper) {
			intakeAutoIn = false;
		}
		if (intakeAutoIn == false) {
			// Intake power equals how much left trigger is pressed down
			flapperPower = Math.max(gamepad1.left_trigger,gamepad2.left_trigger)*(-0.8);
		}
		
		
		robot.intakeSetPower(flapperPower);
		
		double turningPower = -gamepad1.right_stick_x * driveMultiplier * 1.333333;
		double minPower = 0.2;
		double minAngle = 1;
		double angleMultiplier = 0.05;
		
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
