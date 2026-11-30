package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.Locale;

/**
 * Mecanum autonomous for the four-wheel robot, driven by the goBILDA Pinpoint.
 *
 * Non-blocking state machine: each loop() moves the robot a little toward the
 * current step's target and returns. Nothing sleeps or waits.
 *
 * Coordinates (from the Pinpoint, measured from where the robot was when INIT ran):
 *   x = forward (mm), y = left (mm), heading = counter-clockwise positive (degrees).
 *
 * Each step in ROUTE is a move relative to where the robot is when the step starts:
 *   forwardMm  + = forward, - = backward
 *   leftMm     + = left,    - = right
 *   turnDeg    + = left (counter-clockwise), - = right
 *
 * A step ends when the robot is inside the position and heading tolerances, or when
 * its timeout runs out (then the robot moves on and the step is logged as skipped).
 *
 * Driver Station config names (must match exactly):
 *   frontLeft, frontRight, backLeft, backRight  (DC motors, ports 0-3)
 *   pinpoint                                    (goBILDA Pinpoint, I2C port)
 *
 * If the Pinpoint is missing, the robot does not drive at all (it can't know where it is).
 */
@Autonomous(name = "Me  canum Auto", group = "Test")
public class MecanumAuto extends OpMode {

    // ---- Names (must match the Driver Station configuration) ----
    private static final String FRONT_LEFT = "frontLeft";
    private static final String FRONT_RIGHT = "frontRight";
    private static final String BACK_LEFT = "backLeft";
    private static final String BACK_RIGHT = "backRight";
    private static final String PINPOINT = "pinpoint";

    // ---- Motor directions: same as MecanumWheelTest (left REVERSE, right FORWARD) ----
    private static final DcMotorSimple.Direction LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    private static final DcMotorSimple.Direction RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // ---- Pinpoint pod setup. TODO: measure these on this robot. Values copied from MecanumWheelTest. ----
    private static final double FRONT_POD_SIDE_OFFSET_MM = -84.0;     // front pod, sideways from centre of rotation
    private static final double LEFT_POD_FORWARD_OFFSET_MM = -168.0;  // left pod, forward/back from centre of rotation

    // ---- Route: each entry is a move relative to the robot's position when the step starts ----
    private static final Move[] ROUTE = {
            new Move("Forward 600 mm", 600, 0, 0),
            new Move("Turn left 90", 0, 0, 90),
            new Move("Strafe right 300", 0, -300, 0),
    };

    // ---- Control and tolerances ----
    private static final double DRIVE_GAIN = 1.0 / 400.0;        // power per mm of error
    private static final double TURN_GAIN = 0.8;                 // power per radian of error
    private static final double MAX_POWER = 0.5;                 // cap on any axis command
    private static final double MIN_POWER = 0.15;                // enough to move the robot once it's off target
    private static final double POSITION_TOLERANCE_MM = 15.0;
    private static final double HEADING_TOLERANCE_RAD = Math.toRadians(2.0);
    private static final double STEP_TIMEOUT_SEC = 4.0;

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;
    private GoBildaPinpointDriver odo;   // null if the Pinpoint is missing

    private int stepIndex = 0;
    private boolean stepStarted = false;
    private double stepStartSec;
    private double targetX, targetY, targetHeading;  // field target, mm and radians
    private String skipNote = "";

    @Override
    public void init() {
        frontLeft = hardwareMap.get(DcMotor.class, FRONT_LEFT);
        frontRight = hardwareMap.get(DcMotor.class, FRONT_RIGHT);
        backLeft = hardwareMap.get(DcMotor.class, BACK_LEFT);
        backRight = hardwareMap.get(DcMotor.class, BACK_RIGHT);

        frontLeft.setDirection(LEFT_DIRECTION);
        backLeft.setDirection(LEFT_DIRECTION);
        frontRight.setDirection(RIGHT_DIRECTION);
        backRight.setDirection(RIGHT_DIRECTION);

        try {
            odo = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT);
            odo.setOffsets(FRONT_POD_SIDE_OFFSET_MM, LEFT_POD_FORWARD_OFFSET_MM, DistanceUnit.MM);
            odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    GoBildaPinpointDriver.EncoderDirection.FORWARD);
            odo.resetPosAndIMU();   // robot must be still: this sets the start as (0, 0, 0 deg)
        } catch (Exception e) {
            odo = null;
            telemetry.addData("Pinpoint MISSING", e.getMessage());
        }

        telemetry.addData("Status", odo == null ? "NO PINPOINT - will not drive" : "Initialized");
        telemetry.addLine("Mecanum Auto ready. Press START.");
    }

    @Override
    public void loop() {
        if (odo == null) {
            stopDrive();
            telemetry.addData("Status", "Stopped: no Pinpoint");
            return;
        }

        odo.update();  // once per loop, before reading the pose

        if (stepIndex >= ROUTE.length) {
            stopDrive();
            telemetry.addData("Status", "DONE");
            showPose();
            return;
        }

        Move move = ROUTE[stepIndex];
        Pose2D pose = odo.getPosition();
        double x = pose.getX(DistanceUnit.MM);
        double y = pose.getY(DistanceUnit.MM);
        double heading = pose.getHeading(AngleUnit.RADIANS);

        if (!stepStarted) {
            beginStep(move, x, y, heading);
        }

        // Error to the field target, then turned into the robot's own frame.
        double ex = targetX - x;
        double ey = targetY - y;
        double forwardErr = ex * Math.cos(heading) + ey * Math.sin(heading);
        double leftErr = -ex * Math.sin(heading) + ey * Math.cos(heading);
        double headingErr = wrap(targetHeading - heading);

        boolean arrived = Math.hypot(ex, ey) <= POSITION_TOLERANCE_MM
                && Math.abs(headingErr) <= HEADING_TOLERANCE_RAD;
        boolean timedOut = getRuntime() - stepStartSec > STEP_TIMEOUT_SEC;

        if (arrived || timedOut) {
            if (timedOut && !arrived) {
                skipNote = "Step " + (stepIndex + 1) + " timed out, moved on";
            }
            stopDrive();
            stepIndex++;
            stepStarted = false;
            return;
        }

        // Robot-frame commands. Mecanum convention: positive strafe = right, positive rotate = clockwise.
        double forward = shape(forwardErr, DRIVE_GAIN, POSITION_TOLERANCE_MM);
        double strafe = -shape(leftErr, DRIVE_GAIN, POSITION_TOLERANCE_MM);
        double rotate = -shape(headingErr, TURN_GAIN, HEADING_TOLERANCE_RAD);
        drive(forward, strafe, rotate);

        telemetry.addData("Step", (stepIndex + 1) + " of " + ROUTE.length + ": " + move.name);
        telemetry.addData("Error fwd / left mm", String.format(Locale.US, "%+.0f / %+.0f", forwardErr, leftErr));
        telemetry.addData("Error heading deg", String.format(Locale.US, "%+.1f", Math.toDegrees(headingErr)));
        showPose();
        if (!skipNote.isEmpty()) telemetry.addData("Note", skipNote);
    }

    @Override
    public void stop() {
        stopDrive();
    }

    /** Works out the field target for a step, from the robot's pose at the moment it starts. */
    private void beginStep(Move move, double x, double y, double heading) {
        double sinH = Math.sin(heading);
        double cosH = Math.cos(heading);
        targetX = x + move.forwardMm * cosH - move.leftMm * sinH;
        targetY = y + move.forwardMm * sinH + move.leftMm * cosH;
        targetHeading = wrap(heading + Math.toRadians(move.turnDeg));
        stepStartSec = getRuntime();
        stepStarted = true;
    }

    /** Proportional command with a minimum power, so the robot doesn't stall short of the target. */
    private static double shape(double error, double gain, double tolerance) {
        if (Math.abs(error) <= tolerance) return 0;
        double power = clamp(gain * error, -MAX_POWER, MAX_POWER);
        if (Math.abs(power) < MIN_POWER) power = Math.signum(power) * MIN_POWER;
        return power;
    }

    /** Standard mecanum mix. Scales all four wheels together if any one goes past 1. */
    private void drive(double forward, double strafe, double rotate) {
        double fl = forward + strafe + rotate;
        double fr = forward - strafe - rotate;
        double bl = forward - strafe + rotate;
        double br = forward + strafe - rotate;

        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));

        frontLeft.setPower(fl / max);
        frontRight.setPower(fr / max);
        backLeft.setPower(bl / max);
        backRight.setPower(br / max);
    }

    private void stopDrive() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }

    private void showPose() {
        Pose2D pose = odo.getPosition();
        telemetry.addData("Pose", String.format(Locale.US, "x %.0f  y %.0f mm  h %.1f deg",
                pose.getX(DistanceUnit.MM), pose.getY(DistanceUnit.MM),
                pose.getHeading(AngleUnit.DEGREES)));
        telemetry.update();
    }

    private static double clamp(double value, double low, double high) {
        return Math.max(low, Math.min(high, value));
    }

    /** Wraps an angle in radians to the range -PI..PI. */
    private static double wrap(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    /** One route step: a move relative to where the robot is when the step starts. */
    private static final class Move {
        final String name;
        final double forwardMm;
        final double leftMm;
        final double turnDeg;

        Move(String name, double forwardMm, double leftMm, double turnDeg) {
            this.name = name;
            this.forwardMm = forwardMm;
            this.leftMm = leftMm;
            this.turnDeg = turnDeg;
        }
    }
}
