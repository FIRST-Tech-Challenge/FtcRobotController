package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.FLOAT;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

/*
 * Shared hardware setup for the BioBuzz StarterBot. Both the teleop and the autonomous
 * OpModes extend this class, so the motor/servo declarations, the hardwareMap names, the
 * motor directions and the mecanum drive math only live in one place.
 *
 * Call initHardware() from init() in each OpMode.
 */
public abstract class BioBuzzRobotBase extends OpMode {

    /*
     * Direction constants: if a motor or servo spins the wrong way, flip its
     * direction here (FORWARD <-> REVERSE). No other code changes needed.
     */
    // The two launcher motors spin in opposite directions. Flip both if the shot goes the wrong way.
    public static final DcMotorSimple.Direction LEFT_LAUNCHER_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction RIGHT_LAUNCHER_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction INTAKE_DIRECTION = DcMotorSimple.Direction.REVERSE;


    // Declare OpMode members.
    protected DcMotor leftFrontDrive = null;
    protected DcMotor leftBackDrive = null;
    protected DcMotor rightFrontDrive = null;
    protected DcMotor rightBackDrive = null;
    protected DcMotorEx leftLauncher = null;
    protected DcMotorEx rightLauncher = null;
    protected DcMotor intake = null;
    protected Servo transfer = null;
    protected Servo windmill = null;
    protected Servo blocker = null;
    protected Servo collector = null;
    protected Limelight3A limelight = null;

    /*
     * These two variables are used to control the velocity of the launcher motor.
     * They are both in encoder ticks per second. The motors we use in the FIRST Tech Challenge
     * have encoders with a resolution of 28 ticks per revolution. We can convert this to RPM
     * by dividing the value by 28, to get to revolutions per second, before multiplying by 60
     * to get revolutions per minute.
     */
    public static final int LAUNCHER_TARGET_VELOCITY = 1125;
    public static final int LAUNCHER_MIN_VELOCITY = 1050;

    // Other shot speeds for the circle, triangle and cross buttons (square uses the target above).
    // TODO: placeholder values, tune on the robot.
    public static final int LAUNCHER_CIRCLE_VELOCITY = 1325; // circle uses the AprilTag distance shot map; this is its fallback with no tag
    public static final int LAUNCHER_TRIANGLE_VELOCITY = 1225;
    public static final int LAUNCHER_CROSS_VELOCITY = 1250;
    // Shoot sequence timing, shared by the teleop and the autonomous.
    public static final double FEED_DURATION = 2.0;
    public static final double FIRE_DURATION = 1.5;
    public static final double WINDMILL_LEAD_TIME = 0.3; // windmill reaches shooting position this long before the transfer tilts

    // How far below its target the launcher must be before a shot counts as ready.
    public static final int LAUNCHER_READY_MARGIN = LAUNCHER_TARGET_VELOCITY - LAUNCHER_MIN_VELOCITY;

    public static final double TRANSFER_STOW_POSITION = 0.65; // resting, down (measured on the robot with Servo Test)
    public static final double TRANSFER_TILT_POSITION = 0.51;  // up toward the flywheel (measured on the robot)
    public static final double WINDMILL_GUARDING_POSITION = 0.75;
    public static final double WINDMILL_SHOOTING_POSITION = 0.1; // ~45 deg the other way (left) from guarding; servo range is 0-1, so negatives just clamp to 0

    /*
     * Blocker and collector positions on the 0-1 servo scale. On this robot these servos only
     * respond near the middle of their range (0.5 works, 0.0 and 1.0 don't), so the starting
     * positions are 0.5 and the moves are measured from there.
     * Find the exact numbers with "BioBuzz Servo Test" (d-pad up/down nudges by 0.01) and put
     * them here. If a servo moves the wrong way, use 0.5 minus the offset instead of plus.
     */
    public static final double BLOCKER_DOWN_POSITION = 1.5;

    public static final double BLOCKER_UP_POSITION = 0.6;     // ~45 deg up; halved the travel so it doesn't go too far back
    public static final double COLLECTOR_UP_POSITION = 1;    // starting position
    public static final double COLLECTOR_DOWN_POSITION = 0.515;  // ~60 deg down on a 180 deg servo

    /*
     * ---- Distance to the AprilTag (Limelight) ----
     * The Limelight now sits on the FRONT of the robot, above the intake roller, on a vertical
     * bracket bolted to the front cross channel. It faces forward and looks about level. The
     * shooter (flywheels + green ramp) is at the BACK end, so the camera is in front of the
     * shooter and a little to its left. The code below turns the camera's view of the tag into
     * a distance and an aim angle measured from the SHOOTER, not the camera.
     *
     * Camera-to-tag distance comes from the tag's vertical angle (ty), the standard Limelight method:
     *     distance = (TAG_HEIGHT - CAMERA_HEIGHT) / tan(CAMERA_MOUNT_ANGLE + ty)
     * If that formula can't give an answer (for example the camera angle is wrong and the tag
     * appears below the horizon), it falls back to the tag's 3D pose from the Limelight, which
     * needs the tag size set to 3.25 in (82.55 mm) in the Limelight AprilTag pipeline. The pose
     * number doesn't depend on the mount angle, so if "trig" and "pose" disagree on telemetry,
     * CAMERA_MOUNT_ANGLE_DEG is the number to fix.
     *
     * The numbers below were estimated from photos of the new mount (Dec 17), using the 48 mm
     * goBILDA channel for scale. Check each with a tape measure / angle finder.
     *
     * Note: with the camera level and the tags ~20 in above the lens, the tag is only in view
     * from roughly 4 ft away and farther (the Limelight 3A sees about 21 deg above center).
     * For closer shots, tilt the camera up (15-20 deg) and set CAMERA_MOUNT_ANGLE_DEG to match.
     */
    public static final double CAMERA_HEIGHT_IN = 10.5;        // TODO measure: lens center above the tiles (photo estimate)
    public static final double CAMERA_MOUNT_ANGLE_DEG = 0.0;   // TODO measure: degrees the camera tilts up from level (looks level in photos)
    public static final double TAG_HEIGHT_IN = 30.6;           // TODO check: tag center above the tiles (HIVE bottom is 30.6 in)
    // How far the shooter is in front of the camera (+) or behind it (-), so the distance is
    // measured from the shooter, not the camera. The flywheels/green ramp are ~10 in behind
    // the lens (camera at the front edge, shooter near the back).
    public static final double SHOOTER_OFFSET_FROM_CAMERA_IN = -10.0; // TODO measure: lens to flywheel axle, front-to-back
    // How far the camera is to the LEFT (+) or right (-) of the shooter's center line, seen
    // from behind the robot. The Limelight is mounted ~2.3 in left of center.
    public static final double CAMERA_LEFT_OF_SHOOTER_IN = 2.3;      // TODO measure: lens to middle of the two flywheels, side-to-side
    // Smoothing for the distance reading (0-1). Lower = steadier but slower to react.
    public static final double DISTANCE_SMOOTHING = 0.3;
    // Keep the last distance this long after the tag drops out of view (a blink, a bump).
    public static final double TAG_LOST_HOLD_SECONDS = 0.5;

    /*
     * ---- Distance -> launcher velocity (the "shot map") ----
     * Each pair is (distance from the shooter in inches, launcher velocity in ticks/s).
     * For the best mix of accuracy and battery use, every velocity should be the LOWEST speed
     * that still scores reliably from that distance, plus a little margin:
     *   1. Put the robot at one distance (tape measure, or read "Tag distance" on telemetry).
     *   2. Lower the speed until shots start falling short, then raise it until 5 of 5 go in.
     *   3. Add about 25 ticks/s of margin and write that number here.
     * Between two points the speed is blended in a straight line. Closer than the first point
     * uses the first speed; farther than the last point keeps going up on the same slope,
     * capped at LAUNCHER_MAX_SHOT_VELOCITY.
     * TODO: these are starting guesses built around today's 1125-1325 button speeds. Tune them on the field.
     */
    public static final double[] SHOT_DISTANCES_IN = {  24,   36,   48,   60,   72,   96,  120 };
    public static final int[]    SHOT_VELOCITIES   = { 1050, 1100, 1150, 1200, 1250, 1350, 1450 };
    public static final int LAUNCHER_MIN_SHOT_VELOCITY = 950;   // never ask for less than this
    public static final int LAUNCHER_MAX_SHOT_VELOCITY = 1700;  // never ask for more than this (motor max is about 2800)

    // Latest AprilTag reading, filled in by readTag(). tagDistanceIn is NaN when no tag is known.
    protected boolean tagVisible = false;
    protected int tagId = -1;
    // readTag() ignores tags outside this ID range. The default accepts every tag.
    protected int minTagId = 0;
    protected int maxTagId = Integer.MAX_VALUE;
    protected double tagTx = 0;          // camera's horizontal angle to the tag
    protected double tagAimDeg = 0;      // shooter's horizontal angle to the tag (+ = turn right); use this to aim
    protected double tagDistanceIn = Double.NaN;      // smoothed, from the shooter
    protected double tagDistanceTrigIn = Double.NaN;  // raw, from ty (for telemetry/tuning)
    protected double tagDistancePoseIn = Double.NaN;  // raw, from the 3D pose (for telemetry/tuning)
    private final ElapsedTime tagLostTimer = new ElapsedTime();

    // The power last sent to each drive motor, kept here so OpModes can show it in telemetry.
    protected double leftFrontPower;
    protected double rightFrontPower;
    protected double leftBackPower;
    protected double rightBackPower;

    protected void initHardware() {
        /*
         * Initialize the hardware variables. Note that the strings used here as parameters
         * to 'get' must correspond to the names assigned during the robot configuration
         * step.
         */
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        // Mechanisms are optional: tryGet returns null if a device isn't in the robot config,
        // so the robot can drive with only the four wheel motors configured.
        intake = hardwareMap.tryGet(DcMotor.class, "intake");
        leftLauncher = hardwareMap.tryGet(DcMotorEx.class, "left_launcher");
        rightLauncher = hardwareMap.tryGet(DcMotorEx.class, "right_launcher");

        /*
         * To drive forward, most robots need the motor on one side to be reversed,
         * because the axles point in opposite directions. Pushing the left stick forward
         * MUST make robot go forward. So adjust these two lines based on your first test drive.
         * Note: The settings here assume direct drive on left and right wheels. Gear
         * Reduction or 90 Deg drives may require direction flips
         */
        leftFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.REVERSE);

        /*
         * Setting zeroPowerBehavior to BRAKE enables a "brake mode". This causes the motor to
         * slow down much faster when it is coasting. This creates a much more controllable
         * drivetrain. As the robot stops much quicker.
         */
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);

        if (intake != null) {
            intake.setZeroPowerBehavior(BRAKE);
            intake.setDirection(INTAKE_DIRECTION);
        }

        /*
         * Here we set our launcher to the RUN_USING_ENCODER runmode.
         * If you notice that you have no control over the velocity of the motor, it just jumps
         * right to a number much higher than your set point, make sure that your encoders are plugged
         * into the port right beside the motor itself. And that the motors polarity is consistent
         * through any wiring.
         */
        setUpLauncherMotor(leftLauncher, LEFT_LAUNCHER_DIRECTION);
        setUpLauncherMotor(rightLauncher, RIGHT_LAUNCHER_DIRECTION);

        transfer = hardwareMap.tryGet(Servo.class, "transfer");
        if (transfer != null) transfer.setPosition(TRANSFER_STOW_POSITION); // start down

        windmill = hardwareMap.tryGet(Servo.class, "windmill");
        if (windmill != null) windmill.setPosition(WINDMILL_GUARDING_POSITION);

        // Blocker and collector get their first position in start(), the same way the servo
        // test drives them, so they don't fight anything during init.
        blocker = hardwareMap.tryGet(Servo.class, "blocker");
        collector = hardwareMap.tryGet(Servo.class, "collector");

        // Optional camera: pipeline 0 should be the AprilTag pipeline set up in the Limelight web interface.
        // Each OpMode calls limelight.start() itself when it wants results.
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) limelight.pipelineSwitch(0);


    }

    /** Turn on the servo's signal (as the servo test does) and send it to a position. */
    protected static void moveServo(Servo servo, double position) {
        if (servo == null) return;
        if (servo instanceof ServoImplEx) ((ServoImplEx) servo).setPwmEnable();
        servo.setPosition(position);
    }

    protected void mecanumDrive(double forward, double strafe, double rotate) {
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
     * Read the first AprilTag the Limelight sees and update tagVisible, tagId, tagTx and the
     * distance from the shooter to the tag. Call once per loop.
     */
    protected void readTag() {
        tagVisible = false;
        if (limelight == null) return;

        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
            if (tags != null && !tags.isEmpty()) {
                // Use the first tag in the allowed ID range, so autonomous can ignore the other alliance's HIVE.
                for (LLResultTypes.FiducialResult tag : tags) {
                    if (tag.getFiducialId() < minTagId || tag.getFiducialId() > maxTagId) continue;
                    tagVisible = true;
                    tagId = tag.getFiducialId();
                    tagTx = tag.getTargetXDegrees(); // negative = tag is left, positive = right
                    tagAimDeg = tagTx;               // replaced by the shooter-corrected angle when the distance is known
                    updateDistance(tag);
                    break;
                }
            }
        }

        // Forget the distance if the tag has been out of view for a while.
        if (!tagVisible && tagLostTimer.seconds() > TAG_LOST_HOLD_SECONDS) {
            tagDistanceIn = Double.NaN;
        }
    }

    private void updateDistance(LLResultTypes.FiducialResult tag) {
        double heightDiff = TAG_HEIGHT_IN - CAMERA_HEIGHT_IN;

        // 1) Trig from the vertical angle.
        tagDistanceTrigIn = Double.NaN;
        double angleRad = Math.toRadians(CAMERA_MOUNT_ANGLE_DEG + tag.getTargetYDegrees());
        if (angleRad > Math.toRadians(1) && angleRad < Math.toRadians(89)) {
            tagDistanceTrigIn = heightDiff / Math.tan(angleRad);
        }

        // 2) 3D pose: straight-line distance to the tag, then remove the height difference.
        tagDistancePoseIn = Double.NaN;
        Pose3D pose = tag.getTargetPoseCameraSpace();
        if (pose != null && pose.getPosition() != null) {
            Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
            double straight = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            if (straight > 1) {
                double flatSq = straight * straight - heightDiff * heightDiff;
                tagDistancePoseIn = flatSq > 0 ? Math.sqrt(flatSq) : straight;
            }
        }

        // Where the tag is from the camera, split into forward and sideways (right = +).
        double txRad = Math.toRadians(tagTx);
        double camForward, camRight;
        if (!Double.isNaN(tagDistanceTrigIn) && tagDistanceTrigIn > 0) {
            camForward = tagDistanceTrigIn;              // ty gives the forward distance
            camRight = camForward * Math.tan(txRad);
        } else if (!Double.isNaN(tagDistancePoseIn) && tagDistancePoseIn > 0) {
            camForward = tagDistancePoseIn * Math.cos(txRad); // pose gives the flat straight-line distance
            camRight = tagDistancePoseIn * Math.sin(txRad);
        } else {
            return;
        }

        // Move the origin from the camera to the shooter.
        double shooterForward = camForward - SHOOTER_OFFSET_FROM_CAMERA_IN;
        double shooterRight = camRight - CAMERA_LEFT_OF_SHOOTER_IN;
        if (shooterForward <= 0) return;

        tagAimDeg = Math.toDegrees(Math.atan2(shooterRight, shooterForward));
        double shooterDistance = Math.hypot(shooterForward, shooterRight);
        tagDistanceIn = Double.isNaN(tagDistanceIn)
                ? shooterDistance
                : tagDistanceIn + DISTANCE_SMOOTHING * (shooterDistance - tagDistanceIn);
        tagLostTimer.reset();
    }

    /**
     * The launcher velocity (ticks/s) for a shot from this many inches away, read from the
     * shot map above and clamped to LAUNCHER_MIN/MAX_SHOT_VELOCITY.
     */
    public static int velocityForDistance(double distanceIn) {
        double[] d = SHOT_DISTANCES_IN;
        int[] v = SHOT_VELOCITIES;
        double velocity;
        if (distanceIn <= d[0]) {
            velocity = v[0];
        } else {
            // Find the two points around this distance (or the last two, past the end).
            int i = 1;
            while (i < d.length - 1 && distanceIn > d[i]) i++;
            double t = (distanceIn - d[i - 1]) / (d[i] - d[i - 1]);
            velocity = v[i - 1] + t * (v[i] - v[i - 1]);
        }
        return (int) Math.round(Math.max(LAUNCHER_MIN_SHOT_VELOCITY, Math.min(LAUNCHER_MAX_SHOT_VELOCITY, velocity)));
    }

    private void setUpLauncherMotor(DcMotorEx motor, DcMotorSimple.Direction direction) {
        if (motor == null) return;
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(FLOAT);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
    }

    /** True when at least one launcher motor is in the robot config. */
    protected boolean hasLauncher() {
        return leftLauncher != null || rightLauncher != null;
    }

    /** Sets the same velocity (ticks/s) on both launcher motors; their directions make them spin opposite ways. */
    protected void setLauncherVelocity(double velocity) {
        if (leftLauncher != null) leftLauncher.setVelocity(velocity);
        if (rightLauncher != null) rightLauncher.setVelocity(velocity);
    }

    /** Launcher speed (ticks/s) of the slower configured motor, so a shot is ready only when both are up to speed. */
    protected double getLauncherVelocity() {
        double left = leftLauncher != null ? Math.abs(leftLauncher.getVelocity()) : Double.MAX_VALUE;
        double right = rightLauncher != null ? Math.abs(rightLauncher.getVelocity()) : Double.MAX_VALUE;
        double speed = Math.min(left, right);
        return speed == Double.MAX_VALUE ? 0 : speed;
    }

    /** True when there is a recent distance to the tag. */
    protected boolean hasTagDistance() {
        return !Double.isNaN(tagDistanceIn);
    }

    /** Launcher velocity for the current tag distance, or the fallback if no tag is known. */
    protected int distanceShotVelocity(int fallback) {
        return hasTagDistance() ? velocityForDistance(tagDistanceIn) : fallback;
    }

    /** One telemetry line with the distance and the speed it would pick. */
    protected void addTagTelemetry() {
        if (limelight == null) {
            telemetry.addData("Tag", "NO LIMELIGHT");
            return;
        }
        telemetry.addData("Tag", tagVisible ? String.format("id=%d tx=%.1f aim=%.1f", tagId, tagTx, tagAimDeg) : "none");
        if (hasTagDistance()) {
            telemetry.addData("Tag distance", "%.1f in -> %d ticks/s (trig %.1f, pose %.1f)",
                    tagDistanceIn, velocityForDistance(tagDistanceIn), tagDistanceTrigIn, tagDistancePoseIn);
        } else {
            telemetry.addData("Tag distance", "unknown");
        }
    }
}
