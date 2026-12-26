package org.firstinspires.ftc.masters;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//Maybe we can switch back to opmode(rather than linear opmode) sometime in the future...
//Hopefully sometime is January 10th
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.masters.components.Outake;
import org.firstinspires.ftc.masters.components.Init;
import org.firstinspires.ftc.masters.components.Intake;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Biobuzz Teleop")
public class FirstOpmodeBiobuzz extends LinearOpMode {
    //Why are we using Linear Op-mode again? It's so much harder for beginners to understand
    //Definitely not my fault
    //telemetry variables
    boolean armOut = false;
    String intakeCondition = "Off";
    //catapult logic variables
    //Motor power variable for shooting
    double power = 0.0;
    //Timers for shooter logic
    ElapsedTime catapultUpTimer = new ElapsedTime();
    ElapsedTime catapultDownTimer = new ElapsedTime();
    //Drive train speed variable
    double speed = 1.0;
    boolean slowMo = false;

    //Set init
    Init init;
    //Set intake
    Intake intake;
    //Set outake
    Outake outake;
    //Declare motors
    DcMotorEx frontLeft;
    DcMotorEx backLeft;
    DcMotorEx frontRight;
    DcMotorEx backRight;

//initializing drivetrain motors
    public void initializeHardware(){

        frontRight = init.getFrontRight();
        frontLeft = init.getFrontLeft();
        backRight = init.getBackRight();
        backLeft = init.getBackLeft();

    }
    public void runOpMode() throws InterruptedException {
        //initializing hardware(other than drivetrain motors)
        init = new Init(hardwareMap);
        outake = new Outake(init);
        intake = new Intake(init, outake);
        //setting arm to up position
        intake.armUp();


        initializeHardware();

        waitForStart();

        while (opModeIsActive()) {
            //================================Gamepad 1================================\\
            //Turn On/Off slo-mo toggle --> Press A
//            if (gamepad1.aWasPressed() && !slowMo) {
//                speed = 0.5;
//            } else if (gamepad1.aWasPressed() && slowMo) {
//                speed = 1.0;
//            }

            //Call cartesian drive function, passing in left stick x and y, as well as right and left triggers
            cartesianDrive(Math.pow(gamepad1.left_stick_x * speed, 3), -Math.pow(gamepad1.left_stick_y * speed, 3), Math.pow((gamepad1.right_trigger * .8 * speed) - (gamepad1.left_trigger * .8 * speed), 3));

            //================================Gamepad 2================================\\
            //intake on --> dpad right
            if (gamepad2.dpadRightWasPressed()) {
                intake.intakeOn();
                intakeCondition = "On";
                //outake.down();
            }
            //intake reverse --> dpad left
            if (gamepad2.dpadLeftWasPressed()) {
                intake.intakeReverse();
                intakeCondition = "Reverse";
            }
            //intake off --> dpad down
            if (gamepad2.dpadDownWasPressed()) {
                intake.intakeOff();
                intakeCondition = "Off";
            }

            //---------------Catapult Mechanism---------------\\
            //Turn on launching motors, reset up timer --> Hold A
            if (gamepad2.a) {
                power=-1;
                catapultUpTimer= new ElapsedTime();
            }
            //Reverse launching motors, reset catapult down timer --> Hold Right Bumper
            else if (gamepad2.right_bumper) {
                power=1;
                catapultDownTimer= new ElapsedTime();
            }
            //Catapult auto-retract logic
            if (catapultUpTimer != null && catapultUpTimer.milliseconds() > 250) {
               catapultUpTimer = null;
               power = 1;
               catapultDownTimer = new ElapsedTime();
            }
            //Turning off motors after 1.5 seconds
            else if (catapultDownTimer != null && catapultDownTimer.milliseconds() > 1500) {
                catapultDownTimer = null;
                power = 0.0;
            }
            //Setting motor powers
            outake.outakeSetPower(power);

            //Arm down, update arm telemetry variable --> Press Right Trigger
            if (gamepad2.rightTriggerWasPressed()) {
                intake.armDown();
                armOut = true;
            }
            //Arm up, update arm telemetry variable --> Press Left Trigger
            if (gamepad2.leftTriggerWasPressed()){
                intake.armUp();
                armOut = false;
            }
            //================================Telemetry================================\\
            //Add data for telemetry
            telemetry.addData("Intake On/Off/Reverse:", intakeCondition);
            telemetry.addData("Catapult power:", power);
            telemetry.addData("Arm down: ", armOut);
            //Update telemetry
            telemetry.update();
        }
    }

    //Define drive function
    public void cartesianDrive(double x, double y, double t) {

        if (Math.abs(y) < 0.2) {
            y = 0;
        }
        if (Math.abs(x) < 0.2) {
            x = 0;
        }

        double leftFrontPower = y + x + t;
        double leftRearPower = y - x + t;
        double rightFrontPower = y - x - t;
        double rightRearPower = y + x - t;

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(t), 1);

        leftFrontPower /= denominator;
        leftRearPower /= denominator;
        rightFrontPower /= denominator;
        rightRearPower /= denominator;

        frontLeft.setPower(leftFrontPower);
        backLeft.setPower(leftRearPower);
        frontRight.setPower(rightFrontPower);
        backRight.setPower(rightRearPower);
    }
}
