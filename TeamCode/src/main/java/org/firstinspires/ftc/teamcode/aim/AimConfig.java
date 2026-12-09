package org.firstinspires.ftc.teamcode.aim;

/**
 * Every number the auto-aim code depends on lives here.
 *
 * Units used everywhere in this package:
 *   distance = inches, time = seconds, angles = degrees unless a name says "Rad".
 *   Field frame = the same frame the Pinpoint reports (x, y, heading CCW-positive).
 *   Robot frame = +x forward, +y left (Pinpoint convention).
 *   Turret angle 0 = shooter points straight out the robot's front, CCW positive (seen from above).
 *
 * Fields are "public static" (not final) so you can live-tune them with FTC Dashboard
 * by adding @Config above the class if you use Dashboard.
 *
 * Items marked  >>> MEASURE <<<  are placeholders; the code will run with them but will
 * not aim well until you put in your robot's real values.
 */
public class AimConfig {

    // ---------------------------------------------------------------- hardware names
    public static String TURRET_MOTOR   = "Turret";
    public static String FLYWHEEL_MOTOR = "Shooter";
    public static String HOOD_SERVO     = "Hood";      // ignored if HAS_ADJUSTABLE_HOOD = false
    public static String PINPOINT       = "pinpoint";
    public static String TRANSFER_MOTOR = "Transfer";
    public static String GATE_SERVO     = "Gate";
    public static String BACK_TRANSFER_SERVO = "BackTransfer";

    // ---------------------------------------------------------------- feeder (see Feeder.java)
    /** Transfer motor power while the shoot trigger is held (forward, full power). */
    public static double TRANSFER_POWER = 1.0;
    /**
     * Gate servo positions. CLOSED holds the ball back; OPEN lets it into the flywheel.
     * >>> MEASURE with Aim Tuner (gamepad2 dpad) <<<
     */
    public static double GATE_CLOSED = 0.18;
    public static double GATE_OPEN   = 0;
    /**
     * BackTransfer servo moves with the gate: HOLD = wheel pressed on the ball resting against the
     * closed gate (so it spins in place instead of stalling the transfer), FIRE = its position
     * while the gate is open. >>> MEASURE with Aim Tuner (gamepad2 dpad) <<<
     */
    public static double BACK_TRANSFER_HOLD = 0.0;
    public static double BACK_TRANSFER_FIRE = 0.03;

    // ---------------------------------------------------------------- turret gearing
    /**
     * Encoder ticks per revolution of the motor's OUTPUT shaft.
     * goBILDA 5203 435 rpm (13.7:1) = 384.5.  (goBILDA has no 453 rpm motor; if yours is the
     * 435 rpm one, keep 384.5. Otherwise look up "Encoder Resolution" on the motor's product page.)
     */
    public static double TURRET_TICKS_PER_MOTOR_REV = 384.5;
    /** 60 T pinion on the motor driving the 153 T turret gear. */
    public static double TURRET_GEAR_RATIO = 153.0 / 60.0;   // 2.55 motor revs per turret rev
    /** Flip if positive motor power turns the turret clockwise (seen from above). */
    public static boolean TURRET_MOTOR_REVERSED = false;

    /**
     * The motor encoder is relative: it reads 0 wherever the turret is when the OpMode inits.
     * Line the turret up to the same mark before every match and put that mark's angle here.
     */
    public static double TURRET_START_DEG = 0.0;

    /** Soft limits, set a little inside the real cable-chain range (it may be lopsided). >>> MEASURE <<< */
    public static double TURRET_MIN_DEG = -180.0;
    public static double TURRET_MAX_DEG =  180.0;

    // ---------------------------------------------------------------- turret control (motor power units)
    public static double TURRET_KP = 0.025;    // power per degree of error
    public static double TURRET_KD = 0.0006;   // power per deg/s of velocity error
    /** Power per deg/s of commanded turret speed. 1 / free speed at 12 V: 435 rpm / 2.55 = 1024 deg/s. */
    public static double TURRET_KV = 1.0 / 1024.0;
    public static double TURRET_KA = 0.0;      // power per deg/s^2 (start at 0, see README)
    public static double TURRET_KS = 0.04;     // power to break static friction
    public static double TURRET_MAX_POWER = 1.0;
    /** Below this error (deg) the kS kick is not applied, so the turret doesn't buzz. */
    public static double TURRET_DEADBAND_DEG = 0.4;

    // ---------------------------------------------------------------- geometry
    /**
     * Turret rotation axis relative to the robot's center (robot frame): 1.47 in behind, 0.138 in left.
     * This must be measured from the point the Pinpoint reports as the robot's position (the point its
     * pod offsets were measured from). If your pod offsets were measured from a different point than
     * "robot center", measure the turret from that point instead.
     */
    public static double TURRET_OFFSET_X_IN = -1.47;   // negative = behind the center
    public static double TURRET_OFFSET_Y_IN =  0.138;  // positive = left of center
    /** Height of the flywheel's axle above the floor (measured 2026-11-25). */
    public static double FLYWHEEL_CENTER_HEIGHT_IN = 11.19;
    /**
     * Horizontal distance from the turret axis to the flywheel axle, measured along the direction
     * the shooter points (+ = axle is ahead of the turret axis, toward the goal).
     * Measured 2026-11-25: 54 mm in front of the turret center.
     */
    public static double FLYWHEEL_AXLE_FORWARD_IN = 54.0 / 25.4;   // 2.126 in
    /**
     * The ball rides over the top of the flywheel with the hood above it (the usual hooded shooter).
     * Set false if the flywheel is above the ball.
     */
    public static boolean BALL_ABOVE_FLYWHEEL = true;
    /** How much the ball and rhino wheel squash together at release (reduces the center distance). */
    public static double BALL_SQUISH_IN = 0.0;

    // ---------------------------------------------------------------- shoot on the move
    /**
     * How far ahead to predict the robot when aiming: the lag between reading the Pinpoint and
     * the turret/hood actually being where we asked (one loop + motor/servo lag).
     * NOT the feeder delay: the turret keeps tracking while the ball travels to the flywheel,
     * so the aim is recomputed from fresh odometry right up to release. Start at 0.03-0.05.
     */
    public static double AIM_LOOKAHEAD_S = 0.04;
    /** 1.0 = full compensation for robot velocity. Some teams run 0.9-1.0 (see README). */
    public static double SOTM_GAIN = 1.0;
    public static int    SOTM_ITERATIONS = 10;
    /**
     * Use the measured acceleration in the lookahead prediction. Over a 0.04 s lookahead,
     * 80 in/s^2 of acceleration changes the predicted position by only 0.06 in, so this rarely
     * matters; it is noisy, so it is off by default.
     */
    public static boolean USE_ACCEL_PREDICTION = false;
    /** Low-pass filter (0..1, higher = smoother but more lag) for the acceleration estimate. */
    public static double ACCEL_FILTER = 0.7;
    /** Low-pass filter for the turret's feedforward speed. */
    public static double AIM_RATE_FILTER = 0.5;
    /**
     * True if Pinpoint getVelX/getVelY are in the field frame. Check: turn the robot 90 deg,
     * push it straight forward, and see which velocity changes.
     */
    public static boolean PINPOINT_VEL_IS_FIELD_FRAME = true;

    // ---------------------------------------------------------------- flywheel
    /** 6000 rpm bare motor (goBILDA 5203 1:1 or similar): 28 encoder ticks per motor rev. */
    public static double FLYWHEEL_TICKS_PER_REV = 28.0;
    public static double FLYWHEEL_GEAR_RATIO = 1.0;              // wheel revs per motor rev (1:1)
    public static double FLYWHEEL_WHEEL_DIAMETER_IN = 72.0 / 25.4; // 72 mm rhino wheel = 2.835 in
    public static boolean FLYWHEEL_REVERSED = false;

    /**
     * Counter roller on the hood: 28 mm, spinning 2x the flywheel's rpm, its surface moving the
     * same way as the ball (opposite rotation to the flywheel).
     *   flywheel surface speed  = pi * 72 mm * rpm
     *   roller surface speed    = pi * 28 mm * 2 * rpm = 0.778 x the flywheel's
     * With no slip, the ball's center moves at the AVERAGE of the two surfaces (0.889 x the flywheel
     * surface), and it spins backward at (flywheel surface - roller surface) / ball diameter.
     */
    public static double COUNTER_ROLLER_DIAMETER_IN = 28.0 / 25.4;
    public static double COUNTER_ROLLER_SPEED_RATIO = 2.0;       // roller rpm / flywheel rpm

    /**
     * Real exit speed / the no-slip average above. The rhino wheel compresses and the ball slips a
     * little, so this is below 1; 0.85 is a starting guess. Calibrate it (README step 4). >>> MEASURE <<<
     */
    // Calibrated 2026-12-08: from one spot the code asked for 2100 rpm with 0.85, but 3300 rpm scored
    // consistently. rpm scales as 1 / efficiency, so 0.85 * 2100 / 3300 = 0.54.
    // 2026-12-09: raised a little to 0.57 (shots were slightly too hard).
    // 2026-12-09 later: balls ~6 in short at 0.57, so LOWERED to 0.55 (lower efficiency = the code
    // asks for MORE rpm). Short shots -> lower this; long shots -> raise it.
    // 2026-12-09 low arc: balls went well over at 0.55, so RAISED to 0.60 (about 8 % less rpm).
    // 2026-12-09 later: nearly all shots short at 0.60, so LOWERED to 0.57 (about 5 % more rpm).
    public static double EXIT_SPEED_EFFICIENCY = 0.57;
    public static double FLYWHEEL_MAX_RPM = 6000.0;
    public static double FLYWHEEL_KV = 1.0 / 6000.0;  // power per wheel rpm at 12 V
    public static double FLYWHEEL_KP = 0.0008;        // power per rpm of error
    /** Power per (rpm of error x second). Removes the steady-state offset P alone leaves. */
    public static double FLYWHEEL_KI = 0.0015;
    /** Limit on the I term's power correction, so it can't wind up. */
    public static double FLYWHEEL_I_MAX = 0.3;
    /** If the wheel is more than this far below target, apply full power to recover (bang-bang). */
    public static double FLYWHEEL_BOOST_BAND_RPM = 150.0;

    // ---------------------------------------------------------------- hood / launch angle
    public static boolean HAS_ADJUSTABLE_HOOD = true;
    /** Only used if HAS_ADJUSTABLE_HOOD = false. */
    public static double FIXED_LAUNCH_ANGLE_DEG = 50.0;
    /**
     * Two calibration points mapping LAUNCH angle (ball direction above horizontal, not the hood
     * plate's angle) to servo position. Measure by filming shots from the side. >>> MEASURE <<<
     */
    public static double HOOD_ANGLE_A_DEG = 47.58, HOOD_SERVO_A = 0;
    public static double HOOD_ANGLE_B_DEG = 73, HOOD_SERVO_B = 0.08;
    /** Launch angles the hood can actually reach. >>> MEASURE <<< */
    public static double HOOD_MIN_DEG = 47.58, HOOD_MAX_DEG = 74;

    /**
     * Adjustable hood only. Every target has a MINIMUM launch speed (at one special angle); at that
     * speed no hood change can rescue a slower ball. So we spin the wheel for
     * SPEED_HEADROOM x minimum speed. At that speed two arcs hit the goal: a flat (low) one and a
     * steep (high) one, on either side of the minimum-speed angle. When the wheel sags after a
     * shot, the hood moves toward the minimum-speed angle (up on the low arc, down on the high arc)
     * and the ball still goes in, as long as the sag is less than about (1 - 1/SPEED_HEADROOM).
     * On the LOW arc, more headroom = flatter arc but more rpm.
     */
    // 2026-12-09: 1.12 -> 1.06. The flywheel now has more mass and sags less, and 1.12 gave too much
    // power and too high an arc. 1.06 absorbs about a 5 % rpm drop per shot.
    // 2026-12-09 later: 1.06 -> 1.03 for a flatter arc (absorbs about a 3 % rpm drop per shot).
    public static double SPEED_HEADROOM = 1.03;
    /**
     * 2026-12-09: true = shoot the flat (low) arc at the same rpm; the high arc was far too steep.
     * Example at 70 in out and 58 in up: low arc about 59 deg, high arc about 71 deg.
     */
    public static boolean USE_LOW_ARC = true;

    /**
     * Empirical speed fudge vs distance. Drag and spin make the real ball fall short of the
     * no-drag math; tune each entry until shots from that distance land in the middle of the goal.
     * Pairs of {distance in, multiplier}.
     */
    // 2026-12-09: far shots (start corner, about 71 in) went over and close shots fell short, so
    // far distances get less speed and close ones more. Starting guesses: tune each row.
    // Over at that distance -> lower its value by 0.02; short -> raise it by 0.02.
    public static double[][] SPEED_BIAS_TABLE = {
            {24, 1.05}, {48, 1.00}, {72, 0.95}, {150, 0.95}
    };

    // ---------------------------------------------------------------- calibration (AimCalibration)
    /**
     * Turret angle offset (deg) vs distance to the goal: + = aim more to the LEFT. Filled in by
     * pressing Y in the Auto Aim TeleOp. Empty = no offset. Pairs of {distance in, degrees}.
     */
    public static double[][] TURRET_TRIM_TABLE = {};
    /**
     * Load the tables saved from the TeleOp (/sdcard/FIRST/aim_calibration.csv) at start-up. They
     * REPLACE SPEED_BIAS_TABLE and TURRET_TRIM_TABLE above. Set false to use only the values here.
     */
    public static boolean USE_SAVED_CALIBRATION = true;
    /** A saved point replaces any existing point within this distance (in). */
    public static double CAL_MERGE_DISTANCE_IN = 6.0;
    /** Dpad steps in the TeleOp: flywheel speed (fraction, 0.01 = 1 %) and turret angle (deg). */
    public static double TRIM_SPEED_STEP = 0.01;
    public static double TRIM_TURRET_STEP_DEG = 0.5;

    // ---------------------------------------------------------------- firing window
    /** Diameter of the goal opening the ball must pass through. >>> MEASURE from the manual <<< */
    /**
     * The goal opening is a 20 in wide x 14 in tall rectangle, tilted. WIDTH is side to side (as
     * the robot sees it); HEIGHT is the other side, measured along the tilted face.
     */
    public static double GOAL_OPENING_WIDTH_IN  = 20.0;
    public static double GOAL_OPENING_HEIGHT_IN = 14.0;
    /**
     * Tilt of the opening from horizontal: 0 = flat on top (ball drops in), 90 = vertical window
     * facing the robot (ball flies in sideways). The opening is assumed to face the robot, with its
     * top edge farther from the robot than its bottom edge.
     * GOAL_Z in AutoAimTeleOp must be the height of the opening's CENTER.
     */
    public static double GOAL_OPENING_TILT_DEG = 60.0;
    public static double BALL_DIAMETER_IN = 3.0;
    /** Fraction of the theoretical slack we are willing to use (safety margin). */
    public static double MISS_BUDGET_FRACTION = 0.6;

    // ---------------------------------------------------------------- scoring zone
    /*
     * The robot is "in the scoring zone" wherever a ball fired at the target flywheel speed would go
     * in: the rpm is under FLYWHEEL_MAX_RPM, the hood can reach the angle, the predicted miss fits
     * the opening, and the turret can point there. Outside it, the gate stays closed and the robot
     * aims from the first point along its direction of travel that is in the zone (or, if there is
     * none ahead, the nearest one behind it), so it is already lined up and spun up on entry.
     */
    /** How far ahead / behind along the direction of travel to look for the zone, in. */
    public static double ZONE_SEARCH_MAX_IN = 144.0;
    /** Search step, in (refined by bisection afterwards). */
    public static double ZONE_SEARCH_STEP_IN = 3.0;
    /** Below this speed (in/s) the robot counts as standing still: search along the line to the goal. */
    public static double ZONE_MIN_SPEED_IN_S = 3.0;
    /**
     * The zone ends at the goal: the robot is out once its y is more than this past the goal's y
     * (0 = out as soon as robot y > goal y, i.e. y > 58 for the red goal).
     */
    public static double ZONE_PAST_GOAL_Y_MARGIN_IN = 0.0;
}
