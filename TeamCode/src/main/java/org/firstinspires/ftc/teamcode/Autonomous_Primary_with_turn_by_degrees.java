/* Copyright (c) 2017 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/*
 * This OpMode illustrates the concept of driving a path based on time.
 * The code is structured as a LinearOpMode
 *
 * The code assumes that you do NOT have encoders on the wheels,
 *   otherwise you would use: RobotAutoDriveByEncoder;
 *
 *   The desired path in this example is:
 *   - Drive forward for 3 seconds
 *   - Spin right for 1.3 seconds
 *   - Drive Backward for 1 Second
 *
 *  The code is written in a simple form with no optimizations.
 *  However, there are several ways that this type of sequence could be streamlined,
 *
 * Use Android Studio to Copy this Class, and Paste it into your team's code folder with a new name.
 * Remove or comment out the @Disabled line to add this OpMode to the Driver Station OpMode list
 */

@Autonomous(name="Robot: Auto Turn by Degrees Test", group="Robot")
//@Disabled
public class Autonomous_Primary_with_turn_by_degrees extends LinearOpMode {

    // Declare OpMode members.
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo windmillServo = null;



    /*
     * These two variables are used to control the velocity of the launcher motor.
     * They are both in encoder ticks per second. The motors we use in the FIRST Tech Challenge
     * have encoders with a resolution of 28 ticks per revolution. We can convert this to RPM
     * by dividing the value by 28, to get to revolutions per second, before multiplying by 60
     * to get revolutions per minute.
     * We pass the target velocity variable to our motor to set the goal. We use the min velocity
     * in the launch() function to only run the windmill servo when the motor is spinning fast
     * enough to make a successful throw.
     */
    public final int LAUNCHER_TARGET_VELOCITY = 1250; //2678 RPM
    //Setting LAUNCHER_MIN_VELOCITY VERY LOW. CHANGE BACK TO 1200 when done.
    public final int LAUNCHER_MIN_VELOCITY = 1200; //2571 RPM


    /*
     * These four variables store the power we need to apply to the motors. In other cases, we may
     * choose to declare these variables inside the mecanumDrive() function, instead we declare them
     * here so that we can access them in our main loop for telemetry.
     */
    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;
    // Create a variable to set to the intake.
    double intakePower;

    private ElapsedTime    runtime = new ElapsedTime();


    static final double     FORWARD_SPEED = 0.1;
    static final double     MAX_TURN_POWER = 0.5;
    static final double     MIN_TURN_POWER = 0.15;


    // This declares the IMU needed to get the current direction the robot is facing
    IMU imu;

    /**
     * Main autonomous execution routine executed when the OpMode starts.
     * Initializes hardware, performs autonomous tasks (such as launching and turning), and drives the robot.
     */
    @Override
    public void runOpMode() {

        /*
         * Initialize the hardware variables. Note that the strings used here as parameters
         * to 'get' must correspond to the names assigned during the robot configuration
         * step.
         */
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmillServo = hardwareMap.get(CRServo.class, "windmillServo");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");

        //This is from standard code in the sample
        imu = hardwareMap.get(IMU.class, "imu");
        // This needs to be changed to match the orientation on your robot
        RevHubOrientationOnRobot.LogoFacingDirection logoDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.UP;
        RevHubOrientationOnRobot.UsbFacingDirection usbDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

        RevHubOrientationOnRobot orientationOnRobot = new
                RevHubOrientationOnRobot(logoDirection, usbDirection);
        imu.initialize(new IMU.Parameters(orientationOnRobot));


        /*
         * To drive forward, most robots need the motor on one side to be reversed,
         * because the axles point in opposite directions. Pushing the left stick forward
         * MUST make robot go forward. So adjust these two lines based on your first test drive.
         * Note: The settings here assume direct drive on left and right wheels. Gear
         * Reduction or 90 Deg drives may require direction flips
         */
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);
        /*
         * Setting zeroPowerBehavior to BRAKE enables a "brake mode". This causes the motor to
         * slow down much faster when it is coasting. This creates a much more controllable
         * drivetrain. As the robot stops much quicker.
         */
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        /*
         * Here we set our launcher to the RUN_USING_ENCODER runmode.
         * If you notice that you have no control over the velocity of the motor, it just jumps
         * right to a number much higher than your set point, make sure that your encoders are plugged
         * into the port right beside the motor itself. And that the motors polarity is consistent
         * through any wiring.
         */

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        /*
         * set Feeders to an initial value to initialize the servo controller
         */
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        windmillServo.setPower(0);

        /*
         * Much like our drivetrain motors, we set the right intake servo to reverse so that both
         * servos work to pull elements into the intake.
         */
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);
        // Commenting out to make sure that the launcher spins right
        //launcher.setDirection(DcMotorSimple.Direction.REVERSE);

        // Send telemetry message to signify robot waiting;
        telemetry.log().add("Status: Ready to run");

        // Wait for the game to start (driver presses START)
        waitForStart();

        // Reset the yaw heading to 0 degrees when the match starts
        imu.resetYaw();


// Step through each leg of the path, ensuring that the OpMode has not been stopped along the way.//        // Step 1:  Drive forward for 0.5 seconds
//        runtime.reset();
//        while (opModeIsActive() && (runtime.seconds() < 0.5)) {
//            mecanumDrive(FORWARD_SPEED, 0, 0);
//            telemetry.addData("Path", "Leg 1: %4.1f S Elapsed", runtime.seconds());
//            telemetry.update();
//        }
//        //stop rolling forward
//        mecanumDrive(0, 0, 0);

//        // Step 2:  strafe right for 0.5 Second
//        runtime.reset();
//        while (opModeIsActive() && (runtime.seconds() < 3.0)) {
//            mecanumDrive(0, FORWARD_SPEED, 0);
//            telemetry.addData("Path", "Leg 2: %4.1f S Elapsed", runtime.seconds());
//            telemetry.update();
//        }
//        //stop rolling forward
//        mecanumDrive(0, 0, 0);
//
//        // Step 3:  Stop
//        mecanumDrive(0, 0, 0);

        //Add code for starting launcher motor
        telemetry.log().add("Launcher: Starting");

        while (launcher.getVelocity()<LAUNCHER_MIN_VELOCITY) {
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        }
        telemetry.log().add("Launcher: Started");


        //Add code for launching
        telemetry.log().add("Windmill: Starting");

        windmillServo.setPower(1);
        sleep(6000);
        telemetry.log().add("Windmill: Started");

        //Add code for stopping the launcher
        telemetry.log().add("Launcher: stopping");
        windmillServo.setPower(0);
        launcher.setVelocity(0);
        telemetry.log().add("Launcher: Stopped");

        //ADDING CODE TO TEST TURNBYDEGREES

        //turn by 45 degrees clockwise
        telemetry.log().add("TurnByDegrees: 45 Degrees");
        turnByDegrees(45);
        sleep(100);

        //turn by 45 degrees anti-clockwise
        telemetry.log().add("TurnByDegrees: -45 Degrees");
        turnByDegrees(-45);
        sleep(100);

        //turn arround
        telemetry.log().add("TurnByDegrees: Face opposite side");
        turnByDegrees(180);
        sleep(100);

        //turn back to original direction
        telemetry.log().add("TurnByDegrees: Back to front");
        turnByDegrees(-180);
        sleep(100);

        runtime.reset();
        while (opModeIsActive() && (runtime.seconds() < 0.5)) {
            mecanumDrive(FORWARD_SPEED, 0, 0);
            telemetry.addData("Path", "Leg 1: %4.1f S Elapsed", runtime.seconds());         telemetry.update();
        }


        telemetry.log().add("Path: Complete");
        sleep(1000);
    }

    /**
     * Drives the robot using mecanum wheel kinematics based on forward, strafe, and rotation power inputs.
     * Automatically normalizes motor powers if any calculated power exceeds 1.0.
     *
     * @param forward Forward/backward power component (-1.0 to 1.0)
     * @param strafe  Left/right strafing power component (-1.0 to 1.0)
     * @param rotate  Rotational turning power component (-1.0 to 1.0)
     */
    void mecanumDrive(double forward, double strafe, double rotate) {
        leftFrontPower = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower = forward - strafe + rotate;
        rightBackPower = forward + strafe - rotate;

        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        /*
         * Send calculated power to wheels
         */
        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    /**
     * Initiates the automated launch sequence by setting the launcher target velocity
     * and starting the windmill servo.
     */
    void launchAuto() {
        /*
        * starting launcher motor
         */
        launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);


        windmillServo.setPower(1);

    }

    /**
     * Waits until the launcher motor reaches the minimum required operational velocity
     * before proceeding with launching.
     */
    void initLauncher() {
        while(launcher.getVelocity() < LAUNCHER_MIN_VELOCITY) {
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        }
    }

    /**
     * Calculates the shortest heading error between a target angle and current angle,
     * properly accounting for angle wrap-around at +-180 degrees.
     *
     * @param targetAngle  The desired target heading in degrees
     * @param currentAngle The current measured heading in degrees
     * @return The normalized error angle in the range [-180, 180] degrees
     */
    double getHeadingError(double targetAngle, double currentAngle) {
        double error = targetAngle - currentAngle;
        while (error > 180) error -= 360;
        while (error <= -180) error += 360;
        return error;
    }

    /**
     * Turns the robot by a specified relative angle in degrees using IMU feedback and proportional control.
     * Handles angle wrap-around and stops the robot upon reaching the target heading.
     *
     * @param degrees The relative angle to turn in degrees (positive for counter-clockwise, negative for clockwise)
     */
    void turnByDegrees(double degrees) {
        double startYaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        double targetYaw = startYaw + degrees;
        double currentYaw = startYaw;
        double error = getHeadingError(targetYaw, currentYaw);

        telemetry.log().add(String.format("TurnByDegrees: Start (Yaw: %.1f, Target: %.1f)", startYaw, targetYaw));

        // Loop until error is within acceptable tolerance (e.g., 1.0 degree) and opMode is active
        while (opModeIsActive() && Math.abs(error) > 1.0) {
            // Proportional control with speed capping
            double steer = error * 0.02; // Proportional gain

            if (steer > 0) {
                steer = Math.max(steer, MIN_TURN_POWER); // Minimum power to overcome friction
                steer = Math.min(steer, MAX_TURN_POWER);
            } else {
                steer = Math.min(steer, -MIN_TURN_POWER);
                steer = Math.max(steer, -MAX_TURN_POWER);
            }

            mecanumDrive(0, 0, steer);
            sleep(10);

            currentYaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            error = getHeadingError(targetYaw, currentYaw);

            telemetry.addData("TurnByDegrees", "Current: " + currentYaw + " Error: " + error);
            telemetry.update();
        }

        // Stop the robot motors at the end of the turn
        mecanumDrive(0, 0, 0);
        sleep(200); // Brief pause to let robot settle
    }

}
