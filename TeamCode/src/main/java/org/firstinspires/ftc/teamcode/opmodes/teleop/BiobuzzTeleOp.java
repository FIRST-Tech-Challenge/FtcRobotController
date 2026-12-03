package org.firstinspires.ftc.teamcode.opmodes.teleop;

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

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;

/**
 * This file contains a minimal example of a Linear "OpMode". An OpMode is a 'program' that runs
 * in either the autonomous or the TeleOp period of an FTC match. The names of OpModes appear on
 * the menu of the FTC Driver Station. When a selection is made from the menu, the corresponding
 * OpMode class is instantiated on the Robot Controller and executed.
 * .
 * Remove the @Disabled annotation on the next line or two (if present) to add this OpMode to the
 * Driver Station OpMode list, or add a @Disabled annotation to prevent this OpMode from being
 * added to the Driver Station.
 */
@TeleOp(name = "Biobuzz teleop", group = "AAA")

public class BiobuzzTeleOp extends LinearOpMode {

    //Drivetrain
    DcMotor	frontLeft;
    DcMotor	frontRight;
    DcMotor	backLeft;
    DcMotor	backRight;

    //Intake
    DcMotor	frontIntake;
    DcMotor	backIntake;

    //Spindexer
    CRServo splineFrontSpindexer;
    CRServo splineBackSpindexer;

    //Hood
    Servo hood;

    //Flywheels
    public DcMotorEx topShooter = null;
    public DcMotorEx bottomShooter = null;

    //Constants
    public final double SHOOTING_SPEED = 0.83;
    public final double SHOOTING_VELOCITY = 1780;
    public final double PASSING_SPEED = 0.7;
    public final double PASSING_VELOCITY = 1300;//subject to change
    static final double MAX_HOOD_POS = 0.8;// Maximum rotational position
    static final double MIN_HOOD_POS = 0.4;// Minimum rotational position

    //PID values subject to change
    public static final double NEW_P = 20;
    public static final double NEW_I = 0.9;
    public static final double NEW_D = 5.0;
    public static final double NEW_F = 0.0;

    @Override
    public void runOpMode() {

        ////////
        //Init//
        ////////

        //Drivetrain
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        //Intake
        frontIntake = hardwareMap.get(DcMotor.class, "frontIntake");
        backIntake = hardwareMap.get(DcMotor.class, "backIntake");

        //Spindexer
        splineFrontSpindexer = hardwareMap.get(CRServo.class, "SplineFrontSpindexer");
        splineBackSpindexer = hardwareMap.get(CRServo.class, "SplineBackSpindexer");

        // We set the left motors in reverse which is needed for drive trains where the left
        // motors are opposite to the right ones.
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontLeft.setDirection(DcMotor.Direction.REVERSE);

        //Shooter
        topShooter = hardwareMap.get(DcMotorEx.class, "topShooter");
        topShooter.setDirection(DcMotor.Direction.FORWARD);
        topShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bottomShooter = hardwareMap.get(DcMotorEx.class, "bottomShooter");
        bottomShooter.setDirection(DcMotor.Direction.REVERSE);
        bottomShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        //Improved PIDF
        PIDFCoefficients pidfNew = new PIDFCoefficients(NEW_P,NEW_I, NEW_D, NEW_F);
        topShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfNew);

        //Hood
        hood = hardwareMap.get(Servo.class, "Hood");

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        /////////
        //Start//
        /////////

        waitForStart();

        //State for intakes, 1 is in, 0 is neutral, -1 is out
        int intakeState = 0;

        //Shooter stuff
        double targetSpeed = SHOOTING_SPEED;
        double targetVelocity = SHOOTING_VELOCITY;
        boolean flywheelOn = false;

        //Initial Hood Position
        hood.setPosition(MIN_HOOD_POS);

        // run until the end of the match (driver presses STOP)
        while(opModeIsActive()) {

            //Shooter
            boolean isShooting = gamepad1.right_trigger > 0.5;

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

            frontIntake.setPower(-1 * intakeState * intakePower);
            backIntake.setPower(intakeState * intakePower);

            //Spindexer should be on when intake is in

            //Spindexer Code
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

            splineFrontSpindexer.setPower(spindexerPower);
            splineBackSpindexer.setPower(spindexerPower);

            //Shooter
            if(gamepad1.xWasPressed()){
                flywheelOn = !flywheelOn;
            }
            if(gamepad1.dpadUpWasPressed()){
                hood.setPosition(MIN_HOOD_POS);
                targetSpeed = SHOOTING_SPEED;
                targetVelocity = SHOOTING_VELOCITY;
            }
            if(gamepad1.dpadDownWasPressed()){
                hood.setPosition(MAX_HOOD_POS);
                targetSpeed = PASSING_SPEED;
                targetVelocity = PASSING_VELOCITY;
            }

            ////////////////////////////////////////////////
            //Optimal Flywheel velocity around 1760 - 1820//
            ////////////////////////////////////////////////

            //Set Power
            if(flywheelOn){
                topShooter.setVelocity(targetVelocity);
                bottomShooter.setPower(targetSpeed);
            } else {
                topShooter.setPower(0.0);
                bottomShooter.setPower(0.0);
            }

            //Drive
            drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

            telemetry.addData("Status", "Running");
            telemetry.addData("Flywheel Speed:", "%5.2f", topShooter.getVelocity());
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
        frontLeft.setPower(maxSpeed * (frontLeftPower / maxPower));
        frontRight.setPower(maxSpeed * (frontRightPower / maxPower));
        backLeft.setPower(maxSpeed * (backLeftPower / maxPower));
        backRight.setPower(maxSpeed * (backRightPower / maxPower));
    }
}
