package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.FLOAT;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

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
    public static final DcMotorSimple.Direction LAUNCHER_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction INTAKE_DIRECTION = DcMotorSimple.Direction.REVERSE;


    // Declare OpMode members.
    protected DcMotor leftFrontDrive = null;
    protected DcMotor leftBackDrive = null;
    protected DcMotor rightFrontDrive = null;
    protected DcMotor rightBackDrive = null;
    protected DcMotorEx launcher = null;
    protected DcMotor intake = null;
    protected Servo transfer = null;
    protected Servo windmill = null;
    protected Servo blocker = null;
    protected Servo extension = null; // replaces the old collector (same servo)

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
    public static final int LAUNCHER_CIRCLE_VELOCITY = 1325;
    public static final int LAUNCHER_TRIANGLE_VELOCITY = 1225;
    public static final int LAUNCHER_CROSS_VELOCITY = 1025;
    // Shoot sequence timing, shared by the teleop and the autonomous.
    public static final double FEED_DURATION = 2.0;
    public static final double FIRE_DURATION = 1.5;
    public static final double WINDMILL_LEAD_TIME = 0.3; // windmill reaches shooting position this long before the transfer tilts

    // How far below its target the launcher must be before a shot counts as ready.
    public static final int LAUNCHER_READY_MARGIN = LAUNCHER_TARGET_VELOCITY - LAUNCHER_MIN_VELOCITY;

    public static final double TRANSFER_STOW_POSITION = 0.33; // resting, down (measured on the robot with Servo Test)
    public static final double TRANSFER_TILT_POSITION = 0.13;  // up toward the flywheel (measured on the robot)
    public static final double WINDMILL_GUARDING_POSITION = 0.2;
    public static final double WINDMILL_SHOOTING_POSITION = 0.05; // ~45 deg the other way (left) from guarding; servo range is 0-1, so negatives just clamp to 0

    /*
     * Blocker positions on the 0-1 servo scale. On this robot these servos only
     * respond near the middle of their range (0.5 works, 0.0 and 1.0 don't), so the starting
     * positions are 0.5 and the moves are measured from there.
     * Find the exact numbers with "BioBuzz Servo Test" (d-pad up/down nudges by 0.01) and put
     * them here. If a servo moves the wrong way, use 0.5 minus the offset instead of plus.
     */
    public static final double BLOCKER_DOWN_POSITION = 0.30;
    // Up now turns the other way from down (below 0.30 instead of above it), because going
    // the old way the servo hit its end stop before the blocker was all the way up.
    // Same 0.10 travel as before; make it smaller (e.g. 0.15) to go further up.
    public static final double BLOCKER_UP_POSITION = 0.20;

    /*
     * Extension that reaches out to grab balls from the flowers. It replaces the old collector
     * (same servo, new name and positions): one servo, two positions, toggled by the left
     * trigger. Starts retracted (tucked in), which is the position the servo is calibrated to.
     * TODO: placeholder values, find the real ones with "BioBuzz Servo Test" ("extension").
     */
    public static final double EXTENSION_RETRACTED_POSITION = 0.50; // tucked in, starting position
    public static final double EXTENSION_EXTENDED_POSITION = 0.80;  // reaching out to the flower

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
        launcher = hardwareMap.tryGet(DcMotorEx.class, "launcher");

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
        if (launcher != null) {
            launcher.setDirection(LAUNCHER_DIRECTION);
            launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            launcher.setZeroPowerBehavior(FLOAT);
            launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
        }

        transfer = hardwareMap.tryGet(Servo.class, "transfer");
        if (transfer != null) transfer.setPosition(TRANSFER_STOW_POSITION); // start down

        windmill = hardwareMap.tryGet(Servo.class, "windmill");
        if (windmill != null) windmill.setPosition(WINDMILL_GUARDING_POSITION);

        // The blocker gets its first position in start(), the same way the servo test
        // drives it, so it doesn't fight anything during init.
        blocker = hardwareMap.tryGet(Servo.class, "blocker");

        // The extension goes to its tucked-in (not extended) position as soon as INIT is
        // pressed, and stays there until the left trigger extends it in TeleOp.
        // It's the servo that used to be the collector, so the old "collector" name in the
        // robot config still works until it's renamed to "extension".
        extension = hardwareMap.tryGet(Servo.class, "extension");
        if (extension == null) extension = hardwareMap.tryGet(Servo.class, "collector");
        moveServo(extension, EXTENSION_RETRACTED_POSITION);


    }

    /** Send the extension out to grab balls from a flower (true) or tuck it back in (false). */
    protected void setExtension(boolean out) {
        moveServo(extension, out ? EXTENSION_EXTENDED_POSITION : EXTENSION_RETRACTED_POSITION);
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
}
