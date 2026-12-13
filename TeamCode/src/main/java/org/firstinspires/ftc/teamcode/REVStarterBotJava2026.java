package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp
public class REVStarterBotJava2026 extends LinearOpMode {

  private DcMotor intakeMotor;
  private DcMotor flywheel;
  private CRServo crServo;
  private DcMotor rightDrive;
  private Servo pollenServo;
  private DcMotor leftDrive;

  int targetVelocity;
  double pokerUp;
  /**
   * The section below contains the iterative OpMode for the robot to operate so
   * long as "Stop" has not been pressed OR communication to the Driver Station
   * has not been lost.
   */
  @Override
  public void runOpMode() {
    intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
    flywheel = hardwareMap.get(DcMotor.class, "flywheel");
    crServo = hardwareMap.get(CRServo.class, "crServo");
    rightDrive = hardwareMap.get(DcMotor.class, "rightDrive");
    pollenServo = hardwareMap.get(Servo.class, "pollenServo");
    leftDrive = hardwareMap.get(DcMotor.class, "leftDrive");
    // Setting up motors and variables
    rightDrive.setDirection(DcMotor.Direction.REVERSE);
    flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

    targetVelocity = 1160;
    pokerUp = 0.88;
    ElapsedTime loopTimer = new ElapsedTime();

    waitForStart();
    if (opModeIsActive()) {
      // Ensures the servo is up. Runs once after "Play" is pressed.
      pollenServo.setPosition(pokerUp);
      // Reset timer before starting
      loopTimer.reset();

      // Loop for the OpMode containing the functions
      while (opModeIsActive()) {
        double dt = loopTimer.seconds();
        loopTimer.reset();

        intakeControls();
        pollenPoker();
        arcadeDrive(dt);
        flywheelControls();
        // Allows for velocity to be seen on the Driver Station
        telemetry.addData("Flywheel Velocity", ((DcMotorEx) flywheel).getVelocity());
        telemetry.update();
      }
    }
  }

//Below are the individual functions, also called methods, for each system.

  /**
   * Intake Controls
   * This function contains the controls for the intake system using the Core Hex.
   */
  private void intakeControls() {
    // Intake in and out
    if (gamepad1.right_bumper) {
      intakeMotor.setPower(1);
    } else if (gamepad1.right_trigger_pressed) {
      intakeMotor.setPower(-1);
    } else {
      intakeMotor.setPower(0);
    }
  }

  /**
   * Controls for the Pollen poking servo
   * This function contains the code for the servo powered pollen poker on the front of the robot.
   */
  private void pollenPoker() {
    // Servo control for poking out pollen
    if (gamepad1.crossWasPressed()) {
      pollenServo.setPosition(0);
    } else if (gamepad1.circleWasPressed()) {
      pollenServo.setPosition(pokerUp);
    }
  }

  /**
   * Controls for Arcade Drive
   * This function contains the code for the arcade drive controls.
   */
  private void arcadeDrive(double dt) {
    // Correct steering direction
    double deadzone = 0.07;  // Deadzoning, stops small values and stick drift
    double expo = 0.6; // 0 = linear, 1 = cubic
    double smooth = 0.08; // seconds, higher = softer change
    double accel = 2.5; // max power change per second
    double decel = 4.0; // stopping power (faster than acceleration)
    double turnScale = 0.7; // lower = gentler turning

    double turn = shape(-gamepad1.left_stick_x, deadzone, expo) * turnScale;
    double forward = shape(-gamepad1.left_stick_y, deadzone, expo);

    double leftPower = forward + turn;
    double rightPower = forward - turn;

    double max = Math.max(1.0, Math.max(Math.abs(leftPower), Math.abs(rightPower)));
    leftPower/=max;
    rightPower/=max;

    leftDrive.setPower(smooth(leftDrive.getPower(), leftPower, dt, smooth, accel, decel));
    rightDrive.setPower(smooth(rightDrive.getPower(), rightPower, dt, smooth, accel, decel));
  }

  // Following function used to shape the power given - allows the positioning to be spread
  private double shape(double value, double deadzone, double expo){
    double val = Math.abs(value);
    if (val < deadzone) return 0;
    val = (val-deadzone)/(1-deadzone);
    if (value < 0) val *= -1;
    val = expo * val * val * val  + (1-expo)*val;
    return val;
  }

  // Following function to gradually increase the power to get to the target instead of doing it immediately
  private double smooth(double current, double target, double dt, double smooth, double accel, double decel){
    if (Math.abs(target - current) < 0.01) return target;
    double step = (target-current) * (1 - Math.exp(-dt / smooth));
    boolean slowing = Math.abs(target) < Math.abs(current) || target * current < 0;
    double limit = (slowing ? decel: accel) * dt;
    return current + Math.max(-limit, Math.min(limit, step));
  }

  /**
   * Controls for the flywheel - manual and auto sequence
   * This function contains the controls for the flywheel system.
   */
  private void flywheelControls() {
    double feederPower = 0;

    if (gamepad1.triangle) {
      // Spin up without feeding.
      ((DcMotorEx) flywheel).setVelocity(targetVelocity);
    } else if (gamepad1.square) {
      flywheel.setPower(-0.55);
    } else if (gamepad1.left_bumper) {
      DcMotorEx flywheelMotor = (DcMotorEx) flywheel;
      flywheelMotor.setVelocity(targetVelocity);
      double velocity = flywheelMotor.getVelocity();
      if (Math.abs(velocity - targetVelocity) <= 20) {
        feederPower = 1;
      }
    } else {
      // Manual feeding and idle both cut flywheel power.
      flywheel.setPower(0);
      if (gamepad1.dpad_up) {
        feederPower = 1;
      } else if (gamepad1.dpad_down) {
        feederPower = -1;
      }
    }

    crServo.setPower(feederPower);
  }
}
