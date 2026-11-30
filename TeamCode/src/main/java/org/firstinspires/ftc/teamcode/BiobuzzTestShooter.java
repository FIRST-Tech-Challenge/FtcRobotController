/*
Copyright 2026 FIRST Tech Challenge Team 24664

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and
associated documentation files (the "Software"), to deal in the Software without restriction,
including without limitation the rights to use, copy, modify, merge, publish, distribute,
sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all copies or substantial
portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT
NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
*/
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.RoRobot.DriveParameters;

/**
 * This file contains a minimal example of a Linear "OpMode". An OpMode is a 'program' that runs
 * in either the autonomous or the TeleOp period of an FTC match. The names of OpModes appear on
 * the menu of the FTC Driver Station. When an selection is made from the menu, the corresponding
 * OpMode class is instantiated on the Robot Controller and executed.
 *
 * Remove the @Disabled annotation on the next line or two (if present) to add this OpMode to the
 * Driver Station OpMode list, or add a @Disabled annotation to prevent this OpMode from being
 * added to the Driver Station.
 */
@TeleOp

public class BiobuzzTestShooter extends LinearOpMode {
	public RoRobot robot = new RoRobot();
	public ElapsedTime	runtime = new ElapsedTime();
	
	//Flywheels
	public boolean isPassing = false;
	
	//Constants
	public final double SHOOTING_SPEED = 0.72;
	public final double SHOOTING_VELOCITY = 1760;
	public final double SHOOTING_SPEED_INIT = SHOOTING_SPEED; //No longer using shooting_speed_init
	public final double SHOOTING_VELOCITY_INIT = SHOOTING_VELOCITY;
	public final double PASSING_SPEED = 0.77;
	public final double PASSING_VELOCITY = 1500;//subject to change
	static final double MAX_HOOD_POS = 0.8;// Maximum rotational position
	static final double MIN_HOOD_POS = 0.4;// Minimum rotational position
	static final int SPINDEXER_TICKS_PER_QUARTER_TURN = 1844 ;
	static final double TBH_GAIN = 0.00003;

	//TBH variables
	public double TBHpower = 1;
	public double TBHerror;
	public double shooterPower = 1;

	@Override
	public void runOpMode() {
		robot.initializeTeleOp(hardwareMap, (LinearOpMode)this);
		

		DriveParameters slowForward = robot.getDriveParametersForSlowForward();
		DriveParameters mediumForward = robot.getDriveParametersForMediumForward();
		DriveParameters fastForward = robot.getDriveParametersForFastForward();
		DriveParameters turboForward = robot.getDriveParametersForTurbo();
		////////
		//Init//
		////////
		
		while (opModeInInit() ){
			int spindexerPosition = robot.frontLeft.getCurrentPosition();
			telemetry.addData("Spindexer position:", "%6d", spindexerPosition);
			telemetry.addLine("Press x to reset spindexer position to zero");
			telemetry.update();
			if(gamepad1.xWasPressed()){
				
				robot.frontLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
			
				robot.frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
			
			}
		}

		telemetry.addData("Status", "Initialized");
		telemetry.update();


		/////////
		//Start//
		/////////
		
		waitForStart();
		
		//State for intakes, 1 is in, 0 is neutral, -1 is out
		int intakeState = 0;
		
		//Shooter stuff
		double targetSpeed = SHOOTING_SPEED_INIT;
		double targetVelocity = SHOOTING_VELOCITY_INIT;
		boolean flywheelOn = false;
		int currentVariable = 0;
		// P, I, D, other motor power, hood angle
		String[] variableNames = {"P","I","D","other motor","Hood Angle"};
		int numberOfVariables = variableNames.length;
		double stepSize = 0.2;
		
		//Initial Hood Position
		robot.hood.setPosition(MIN_HOOD_POS);
		
		// run until the end of the match (driver presses STOP)
		while(opModeIsActive()) {
			
			//Shooter
			boolean isShooting = false;
			if (gamepad1.rightTriggerWasPressed()){
				shoot();
			}
			
			
			
			//Intake Code
			if(gamepad1.aWasPressed()) {
				//toggle intake forward
				if(intakeState == 1) {
					intakeState = 0;
				}
				else {
					intakeState = 1;
				}
			}
			if(gamepad1.bWasPressed()) {
			//toggle intake backwards
				if(intakeState == -1) {
					intakeState = 0;
				}
				else {
					intakeState = -1;
				}
			}
			
			double intakePower = 1;
			
			robot.frontIntake.setPower(-1 * intakeState * intakePower);
			robot.backIntake.setPower(intakeState * intakePower);
			
			//Spindexer should be on when intake is in
			
			//Spindexer Code
			int spindexerPosition = robot.frontLeft.getCurrentPosition();
			double spindexerPower = 0;
			
			if(isShooting){
				//Shooting has priority over intake
				spindexerPower = -0.75;
				//flywheelOn = true;
			}
			else if (intakeState == 1){
				spindexerPower = 0.1;
			}
			else{
				spindexerPower = 0;
			}
			
			robot.splineFrontSpindexer.setPower(spindexerPower);
			robot.splineBackSpindexer.setPower(spindexerPower);
			
			//Shooter
			
			if(gamepad1.xWasPressed()){
				flywheelOn = !flywheelOn;
			}
			if(gamepad1.dpadUpWasPressed()){
				robot.hood.setPosition(MIN_HOOD_POS);
				isPassing = false;
				targetSpeed = SHOOTING_SPEED_INIT;
				targetVelocity = SHOOTING_VELOCITY_INIT;
			}
			if(gamepad1.dpadDownWasPressed()){
				robot.hood.setPosition(MAX_HOOD_POS);
				isPassing= true;
				targetSpeed = PASSING_SPEED;
				targetVelocity = PASSING_VELOCITY;
			}
			
			////////////////////////////////////////////////
			//Optimal Flywheel velocity around 1760 - 1820//
			////////////////////////////////////////////////
			
			//Set Power
			if(flywheelOn){
				setShooterPower();
			} else {
				robot.topShooter.setPower(0.0);
				robot.bottomShooter.setPower(0.0);
			}
		
			//Drive
			if (gamepad1.y) {
				robot.stepStrafeTowardPoseD(-50,-50,43, mediumForward);
					
			} else {
				drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
			}		
			
			telemetry.addData("Status", "Running");
			telemetry.addData("Flywheel Speed:", "%5.2f", robot.topShooter.getVelocity());
			telemetry.addData("Spindexer position:", "%6d", spindexerPosition);
			telemetry.update();
			
			
		}
	}
	
	public void drive(double forward, double right, double rotate) {
		// This calculates the power needed for each wheel based on the amount of forward,
		// strafe right, and rotate
		double frontLeftPower = forward + right + rotate;
		double frontRightPower = forward - right - rotate;
		double backRightPower = forward + right - rotate;
		double backLeftPower = forward - right + rotate;

		double maxPower = 1.0;
		double maxSpeed = 0.7;  // make this slower for outreaches
		
		if(gamepad1.left_trigger>0.5){
			maxSpeed=1;
			
		}

		// This is needed to make sure we don't pass > 1.0 to any wheel
		// It allows us to keep all of the motors in proportion to what they should
		// be and not get clipped
		maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
		maxPower = Math.max(maxPower, Math.abs(frontRightPower));
		maxPower = Math.max(maxPower, Math.abs(backRightPower));
		maxPower = Math.max(maxPower, Math.abs(backLeftPower));

		// We multiply by maxSpeed so that it can be set lower for outreaches
		// When someone is driving the robot, we may not want to allow full
		// speed.
		robot.frontLeft.setPower(maxSpeed * (frontLeftPower / maxPower));
		robot.frontRight.setPower(maxSpeed * (frontRightPower / maxPower));
		robot.backLeft.setPower(maxSpeed * (backLeftPower / maxPower));
		robot.backRight.setPower(maxSpeed * (backRightPower / maxPower));
	}
	
	
	
	
	//Spindexer
	public void shoot(){
		while(opModeIsActive() && gamepad1.right_trigger > 0.5){
			if(isSpeedStable ()){
				spindexerToOneWhileTrigger();
				double endTime = runtime.seconds() + 0.5;
				while (runtime.seconds() < endTime){
					setShooterPower();
					
				}
			}
		}	
	}
	
	public void spindexerToTwo(){
		int spindexerPosition = robot.frontLeft.getCurrentPosition();
		int nQuarterTurns = spindexerPosition/ SPINDEXER_TICKS_PER_QUARTER_TURN;
		int targetPos = nQuarterTurns * SPINDEXER_TICKS_PER_QUARTER_TURN;
		if (targetPos > spindexerPosition){
			targetPos -= SPINDEXER_TICKS_PER_QUARTER_TURN;
		}
		targetPos += 2.25*SPINDEXER_TICKS_PER_QUARTER_TURN;	//3 because turning to zero overshot
		double spindexerPower = -0.75;
		robot.splineFrontSpindexer.setPower(spindexerPower);
		robot.splineBackSpindexer.setPower(spindexerPower);
		
		runtime.reset();
		
		while(opModeIsActive() && runtime.seconds()<= 0.5){
			spindexerPosition = robot.frontLeft.getCurrentPosition();
			if (spindexerPosition >= targetPos){
				break;
			}
		}
		
		spindexerPower = 0.0;
		robot.splineFrontSpindexer.setPower(spindexerPower);
		robot.splineBackSpindexer.setPower(spindexerPower);

		
	}
	
	
	public void spindexerToZero(){
		int spindexerPosition = robot.frontLeft.getCurrentPosition();
		int nQuarterTurns = spindexerPosition/ SPINDEXER_TICKS_PER_QUARTER_TURN;
		int targetPos = nQuarterTurns * SPINDEXER_TICKS_PER_QUARTER_TURN;
		if (targetPos > spindexerPosition){
			targetPos -= SPINDEXER_TICKS_PER_QUARTER_TURN;
		}
		double spindexerPower = 0.75;
		robot.splineFrontSpindexer.setPower(spindexerPower);
		robot.splineBackSpindexer.setPower(spindexerPower);
					
		runtime.reset();
		
		while(opModeIsActive() && runtime.seconds()<= 0.5){
			spindexerPosition = robot.frontLeft.getCurrentPosition();
			if (spindexerPosition <= targetPos){
				break;
			}
		}
		
		spindexerPower = 0.0;
		robot.splineFrontSpindexer.setPower(spindexerPower);
		robot.splineBackSpindexer.setPower(spindexerPower);
	}
	
	public void rampUpSpeed(){

		double targetVelocity;
		double targetSpeed;
		if(isPassing){
			targetVelocity = PASSING_VELOCITY;
			targetSpeed=PASSING_SPEED;
		}
		else{
			targetVelocity = SHOOTING_VELOCITY + 40;
			targetSpeed = SHOOTING_SPEED + 0.03;
		}
		robot.topShooter.setVelocity(targetVelocity + 20);
		robot.bottomShooter.setPower(targetSpeed);
		
		runtime.reset();
		
		while(opModeIsActive() && runtime.seconds()<= 0.75){
			if (robot.topShooter.getVelocity() >= targetVelocity ){
				break;
			}	
		}
		
	}	

	
	public void rampDownSpeed() {
		if(isPassing){
			robot.topShooter.setVelocity(PASSING_VELOCITY);
			robot.bottomShooter.setPower(PASSING_SPEED);
		}
		else{
			robot.topShooter.setVelocity(SHOOTING_VELOCITY_INIT);
			robot.bottomShooter.setPower(SHOOTING_SPEED_INIT);
		}
	}
	
		
	public void spindexerToOneWhileTrigger(){
		int spindexerPosition = robot.frontLeft.getCurrentPosition();
		int nQuarterTurns = spindexerPosition/ SPINDEXER_TICKS_PER_QUARTER_TURN;
		int targetPos = nQuarterTurns * SPINDEXER_TICKS_PER_QUARTER_TURN;
		if (targetPos > spindexerPosition){
			targetPos -= SPINDEXER_TICKS_PER_QUARTER_TURN;
		}
		targetPos += 1*SPINDEXER_TICKS_PER_QUARTER_TURN;	//3 because turining to zero overshot
		double spindexerPower = -0.75;
		robot.splineFrontSpindexer.setPower(spindexerPower);
		robot.splineBackSpindexer.setPower(spindexerPower);
		
		while(opModeIsActive() && gamepad1.right_trigger > 0.5){
			spindexerPosition = robot.frontLeft.getCurrentPosition();
			if (spindexerPosition >= targetPos){
				break;
			}
		}
		
		spindexerPower = 0.0;
		robot.splineFrontSpindexer.setPower(spindexerPower);
		robot.splineBackSpindexer.setPower(spindexerPower);

		
	}
	
	
	public boolean isSpeedStable (){
		int counter = 0;
		double powerSum= 0.0;
		
		while(opModeIsActive() && gamepad1.right_trigger > 0.5){
			double currentError = setShooterPower();
			telemetry.addData("Shooter error", "%5.2f", currentError);
			telemetry.update();
			if (Math.abs(currentError) <= 20 ){
				counter += 1;
				powerSum += shooterPower;
			}	
			else{
				counter = 0 ;
				powerSum = 0;
			}
			if (counter > 100 ){
				shooterPower = powerSum/counter;
				robot.topShooter.setPower(shooterPower);
				robot.bottomShooter.setPower(shooterPower);
				return true;
			}
		}
		return false;
		
	}	
	
	public double setShooterPower(){
		
		double targetVelocity;
		if(isPassing){
			targetVelocity = PASSING_VELOCITY;
		}
		else{
			targetVelocity = SHOOTING_VELOCITY;
		}
		double currentVelocity = robot.topShooter.getVelocity();

		double newError = currentVelocity - targetVelocity;
		double delta = TBH_GAIN * newError;
		shooterPower -= delta;
		shooterPower = Range.clip(shooterPower, 0.5, 1.0);
		if (Math.signum(newError) != Math.signum(TBHerror)) {
			shooterPower = (shooterPower + TBHpower)/2.00;
			TBHpower = shooterPower;
			TBHerror = newError;
		}
		robot.bottomShooter.setPower(shooterPower);
		robot.topShooter.setPower(shooterPower);
		
		return newError;
	}


}