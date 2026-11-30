package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.Locale;

/**
 * Mecanum drive TeleOp for the four-wheel robot. No odometry, no launcher, no IMU.
 *
 * Gamepad 1:
 *   Left stick up / down     drive forward / backward
 *   Left stick left / right  strafe left / right
 *   Right stick left / right turn counter-clockwise / clockwise
 *   Left bumper (hold)       slow mode (30% power instead of full)
 *a
 * Motor names must match the Driver Station configuration: frontLeft, frontRight, backLeft, backRight.
 * If the robot drives or strafes the wrong way, check the direction constants below.
 */
@TeleOp(name = "Mecanum TeleOp", group = "Test")
public class MecanumTeleOp extends OpMode {

    GoBildaPinpointDriver odo; //Declare Odometry Computer

    // Names must match the Driver Station configuration exactly.
    private static final String FRONT_LEFT = "frontLeft";
    private static final String FRONT_RIGHT = "frontRight";
    private static final String BACK_LEFT = "backLeft";
    private static final String BACK_RIGHT = "backRight";

    // Direction of each side. Same as the other team OpModes: both sides REVERSE.
    private static final DcMotorSimple.Direction LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    private static final DcMotorSimple.Direction RIGHT_DIRECTION = DcMotorSimple.Direction.REVERSE;

    private static final double FULL_POWER = 1.0;     // top speed
    private static final double SLOW_POWER = 0.3;     // top speed while the left bumper is held
    private static final double DEADBAND = 0.05;      // ignore small stick drift

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;



    @Override
    public void init() {
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        frontLeft = hardwareMap.get(DcMotor.class, FRONT_LEFT);
        frontRight = hardwareMap.get(DcMotor.class, FRONT_RIGHT);
        backLeft = hardwareMap.get(DcMotor.class, BACK_LEFT);
        backRight = hardwareMap.get(DcMotor.class, BACK_RIGHT);

        frontLeft.setDirection(RIGHT_DIRECTION);
        backLeft.setDirection(RIGHT_DIRECTION);
        frontRight.setDirection(LEFT_DIRECTION);
        backRight.setDirection(LEFT_DIRECTION);

        // Odometry computer configuration
        odo.setOffsets(-84.0, -168.0, DistanceUnit.MM); //these are tuned for 3110-0002-0001 Product Insight #1
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);


        telemetry.addData("Status", "Initialized");
        telemetry.addData("X offset", odo.getXOffset(DistanceUnit.MM));
        telemetry.addData("Y offset", odo.getYOffset(DistanceUnit.MM));
        telemetry.addData("Device Version Number:", odo.getDeviceVersion());
        telemetry.addData("Heading Scalar", odo.getYawScalar());
        telemetry.addData("X:", odo.getPosX(DistanceUnit.MM));
        telemetry.addData("X:", odo.getPosY(DistanceUnit.MM));

        telemetry.update();

        odo.resetPosAndIMU();
        /*
            gets the current Position (x & y in mm, and heading in degrees) of the robot, and prints it.
             */
        Pose2D pos = odo.getPosition();
        String data = String.format(Locale.US, "{X: %.3f, Y: %.3f, H: %.3f}", pos.getX(DistanceUnit.MM), pos.getY(DistanceUnit.MM), pos.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Position", data);

        /*
            gets the current Velocity (x & y in mm/sec and heading in degrees/sec) and prints it.
        */
        String velocity = String.format(Locale.US,"{XVel: %.3f, YVel: %.3f, HVel: %.3f}", odo.getVelX(DistanceUnit.MM), odo.getVelY(DistanceUnit.MM), odo.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
        telemetry.addData("Velocity", velocity);

        //Set the current position
        Pose2D startingPosition = new Pose2D(DistanceUnit.MM, -923.925, 1602.47, AngleUnit.DEGREES, 0);
        odo.setPosition(startingPosition);

        telemetry.addData("startingPosition", startingPosition.toString());
        telemetry.addData("X offset", odo.getXOffset(DistanceUnit.MM));
        telemetry.addData("Y offset", odo.getYOffset(DistanceUnit.MM));
        telemetry.update();
        telemetry.addLine("Mecanum TeleOp ready. Press START.");
    }

    public void moveRobot() {

        double forward = gamepad1.left_stick_y;  // y-axis
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        Pose2D pos = odo.getPosition();
        double heading = pos.getHeading(AngleUnit.RADIANS);

        double cosAngle = Math.cos((Math.PI / 2) - heading);
        double sinAngle = Math.sin((Math.PI / 2) - heading);

        double globalStrafe  = -forward * sinAngle + strafe * cosAngle;
        double globalForward =  forward * cosAngle + strafe * sinAngle;

        double[] newWheelSpeeds = new double[4];

        newWheelSpeeds[0] = globalForward + globalStrafe + rotate;
        newWheelSpeeds[1] = globalForward - globalStrafe - rotate;
        newWheelSpeeds[2] = globalForward - globalStrafe + rotate;
        newWheelSpeeds[3] = globalForward + globalStrafe - rotate;

        frontLeft.setPower(newWheelSpeeds[0]);
        frontRight.setPower(newWheelSpeeds[1]);
        backLeft.setPower(newWheelSpeeds[2]);
        backRight.setPower(newWheelSpeeds[3]);

        telemetry.addData("Robot XPos: ", pos.getX(DistanceUnit.MM));
        telemetry.addData("Robot YPos: ", pos.getY(DistanceUnit.MM));  // keep whatever unit you had
        telemetry.addData("Robot Heading: ", heading);
        telemetry.addData("Forward Speed : ", globalForward);
        telemetry.addData("Strafe Speed : ", globalStrafe);
    }

    @Override
    public void loop() {
        moveRobot();

        Pose2D position = odo.getPosition();
        telemetry.addData("Robot X: ", position.getX(DistanceUnit.MM));
        telemetry.addData("Robot Y: ", position.getY(DistanceUnit.MM));
        telemetry.addData("Robot X Angle", position.getHeading(AngleUnit.DEGREES));

        odo.update();

    }



   /* public void init() {
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");
        frontLeft = hardwareMap.get(DcMotor.class, FRONT_LEFT);
        frontRight = hardwareMap.get(DcMotor.class, FRONT_RIGHT);
        backLeft = hardwareMap.get(DcMotor.class, BACK_LEFT);
        backRight = hardwareMap.get(DcMotor.class, BACK_RIGHT);

        frontLeft.setDirection(LEFT_DIRECTION);
        backLeft.setDirection(LEFT_DIRECTION);
        frontRight.setDirection(RIGHT_DIRECTION);
        backRight.setDirection(RIGHT_DIRECTION);

        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        telemetry.addLine("Mecanum TeleOp ready. Press START.");
    }

    @Override
    public void loop() {
        // Stick up is negative on the gamepad, so negate it: forward = positive.
        double forward = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(gamepad1.left_stick_x);   // right = positive
        double turn = deadband(gamepad1.right_stick_x);    // clockwise = positive

        // Standard mecanum mix. Each wheel gets its share of forward, strafe and turn.
        double fl = forward + strafe + turn;
        double fr = forward - strafe - turn;
        double bl = forward - strafe + turn;
        double br = forward + strafe - turn;

        // If any wheel goes past 1, divide all four by the same amount so the mix stays the same.
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));
        double speed = gamepad1.left_bumper ? SLOW_POWER : FULL_POWER;

        frontLeft.setPower(speed * fl / max);
        frontRight.setPower(speed * fr / max);
        backLeft.setPower(speed * bl / max);
        backRight.setPower(speed * br / max);

        telemetry.addData("Mode", gamepad1.left_bumper ? "SLOW (30%)" : "FULL");
        telemetry.addData("Sticks", "forward %+.2f  strafe %+.2f  turn %+.2f", forward, strafe, turn);
        telemetry.addData("Wheel power FL / FR", "%+.2f / %+.2f", frontLeft.getPower(), frontRight.getPower());
        telemetry.addData("Wheel power BL / BR", "%+.2f / %+.2f", backLeft.getPower(), backRight.getPower());
    }

    */

    @Override
    public void stop() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }

    /** Returns 0 for small stick movements, so the robot doesn't creep when the sticks are at rest. */
    private static double deadband(double value) {
        return Math.abs(value) < DEADBAND ? 0 : value;
    }
}
