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
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.hardware.limelightvision.LLResult;
import java.util.ArrayList;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.RoRobot.DriveParameters;
import com.qualcomm.robotcore.util.Range;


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
@Autonomous

public class BiobuzzAutoShoot1 extends LinearOpMode {
	public RoRobot robot = new RoRobot();
	
	public ElapsedTime	runtime = new ElapsedTime();
	private VoltageSensor expansionHubVoltage = null;

	public boolean isPassing = false;
	
	//Constants
	public final double SHOOTING_SPEED = 0.72;
	public final double SHOOTING_VELOCITY = 1700;//USED TO BE 1700
	public final double SHOOTING_SPEED_INIT = SHOOTING_SPEED; //No longer using shooting_speed_init
	public final double SHOOTING_VELOCITY_INIT = SHOOTING_VELOCITY;
	public final double PASSING_SPEED = 0.77;
	public final double PASSING_VELOCITY = 1500;//subject to change
	static final double MAX_HOOD_POS = 0.8;// Maximum rotational position
	static final double MIN_HOOD_POS = 0.4;// Minimum rotational position
	static final int SPINDEXER_TICKS_PER_QUARTER_TURN = 1844 ;
	static final double TBH_GAIN = 0.0001;
	
	//PID values subject to change
	public static final double NEW_P = 55;
	public static final double NEW_I = 1.0;
	public static final double NEW_D = 0.0;
	public static final double NEW_F = 0.9;

	//TBH variables
	public double TBHpower = 1;
	public double TBHerror;
	public double shooterPower = 1;


	@Override
	public void runOpMode() {
		
		robot.initializeAuto(hardwareMap, (LinearOpMode)this);
		

		DriveParameters slowForward = robot.getDriveParametersForSlowForward();
		DriveParameters mediumForward = robot.getDriveParametersForMediumForward();
		DriveParameters fastForward = robot.getDriveParametersForFastForward();
		DriveParameters turboForward = robot.getDriveParametersForTurbo();
		


		// the robot starting pos
		// for init test pos is 0,0,0
		robot.setPoseD(-37.86, -62.77, 90);

		while (opModeInInit()) {

			robot.updatePose();
			robot.reportPositionData();
		}
	
		/////////
		//START//
		/////////
		
		waitForStart();
		
		robot.setBrakes();
		
		//test for init test is forward 10in, turn 90 degrees, strafe right 5in
		//-29.588 -54.219, 44.075
		robot.strafeToPoseAndStopD(-46.432,-54.219,90, mediumForward);
		robot.turnToHeadingDAndStop(44.075,mediumForward);
		//robot.strafeToPoseAndStopD(15,15,0, mediumForward);
		for (int i=0; i<7; i++) {
			shoot();
		}

		robot.bottomShooter.setPower(0);
		robot.topShooter.setPower(0);
		intake(1);
		robot.strafeToPoseAndStopD(-58,-54,90, mediumForward);
		robot.strafeToPoseAndStopD(-60,-62,90, mediumForward);
		sleep(500);
		robot.strafeToPoseAndStopD(-46,-54.219,90, mediumForward); 
		robot.strafeToPoseAndStopD(-60.432,-62.219,90, mediumForward);//goes back towards the corner
		robot.strafeToPoseAndStopD(-46.432,-54.219,90, mediumForward);

		
		//robot.strafeToPoseAndStopD(-58,-54.219,90, mediumForward);
		//robot.strafeToPoseAndStopD(-46.432,-54.219,44.075, mediumForward);
		// (int i=0; i<7; i++) {
		//	shoot();
		//}
		
		//sleep(1000);
		//intake(0);
		intake(-1);
		
		robot.turnToHeadingDAndStop(90,mediumForward);
		
		//-55.67, 24.249, 90, mediumForward
		robot.strafeToPoseAndStopD(-55.67,24.249,90,mediumForward);
		// -60.797, -62.77, 90
		
		sleep(1000);
		
	}

	public void intake(double multiplier) {
		double spindexerPower = 0.1;
		double intakePower = 1.0;
		robot.backIntake.setPower(multiplier * intakePower);
		robot.splineFrontSpindexer.setPower(multiplier * spindexerPower);
		robot.splineBackSpindexer.setPower(multiplier * spindexerPower);
	}
	
	
	//Spindexer
	public void shoot(){
		isSpeedStable ();
		spindexerToOne();
	}
	
	public void spindexerToOne(){
		int spindexerPosition = robot.frontLeft.getCurrentPosition();
		int nQuarterTurns = spindexerPosition/ SPINDEXER_TICKS_PER_QUARTER_TURN;
		int targetPos = nQuarterTurns * SPINDEXER_TICKS_PER_QUARTER_TURN;
		if (targetPos > spindexerPosition){
			targetPos -= SPINDEXER_TICKS_PER_QUARTER_TURN;
		}
		targetPos += SPINDEXER_TICKS_PER_QUARTER_TURN;	//3 because turning to zero overshot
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
	

	public boolean isSpeedStable (){
		int counter = 0;
		double powerSum = 0.0;
		
		runtime.reset();
		
		
		//Current best version: currentError: <= 200, 
		while(opModeIsActive() && runtime.seconds()<= 10.0){
			double currentError = setShooterPower();
			telemetry.addData("Shooter error", "%5.2f", currentError);
			telemetry.update();
			if (Math.abs(currentError) <= 200 ){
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
