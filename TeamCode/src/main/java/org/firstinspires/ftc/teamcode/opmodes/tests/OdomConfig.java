package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.acmerobotics.dashboard.config.Config;

/**
 * Every odometry / navigation number lives here so OdomTuner and OdomTeleOp read the SAME values.
 *
 * Workflow:
 *   1. Run "Odom Tuner", work through the pages. Each page can APPLY its results to these live values
 *      (they persist until the Robot Controller app is restarted, so you can go straight to "Odom TeleOp").
 *   2. Copy the numbers the tuner prints into the defaults below so they survive a restart.
 *
 * FIELD FRAME used everywhere (inches, radians):
 *   origin = field centre, audience at the BOTTOM of the picture.
 *   +X = toward the BLUE alliance area (right from the audience), +Y = away from the audience (far wall).
 *   heading 0 = facing +X, positive = counter-clockwise (so +90 deg = facing the far wall).
 *   The Pinpoint pose is forced into this frame by the corner reset.
 */
@Config
public class OdomConfig {

    private OdomConfig() { }

    // =========================================================
    // ROBOT GEOMETRY  (distance from the Pinpoint tracking point to each edge of the robot)
    // =========================================================
    public static double ROBOT_FRONT_IN = 9.0;
    public static double ROBOT_BACK_IN = 9.0;
    public static double ROBOT_LEFT_IN = 9.0;
    public static double ROBOT_RIGHT_IN = 9.0;

    // =========================================================
    // PINPOINT
    // =========================================================
    // Set false if you already configure offsets somewhere else.
    public static boolean APPLY_POD_OFFSETS = true;
    public static double POD_X_OFFSET_MM = -8;   // X (forward) pod: sideways offset from tracking point, LEFT = +
    public static double POD_Y_OFFSET_MM = 1;   // Y (strafe) pod: forward offset from tracking point, FORWARD = +
    public static boolean X_POD_REVERSED = true;
    public static boolean Y_POD_REVERSED = true;
    public static double POD_TICKS_PER_MM = 19.89436789; // 4-bar pod. Swingarm pod = 13.26291192

    // true = trust the pose that is already in the Pinpoint at start (e.g. carried over from an Auto that
    // used THIS field frame). false = auto-nav stays locked until the first corner reset.
    public static boolean ASSUME_REFERENCED_AT_START = true;
    public static double MAX_PLAUSIBLE_SPEED_INPS = 160.0; // faster than this between two reads = pose jump
    public static double OUT_OF_FIELD_TOL_IN = 6.0;        // pose further outside the walls than this = lost

    // =========================================================
    // CORNER RESET  (gamepad1 BACK, held)
    // =========================================================

    // Exact manual odometry reset position (inches)
    // RED alliance reset position (inches)
    public static double RESET_RED_X_IN = -14.50;
    public static double RESET_RED_Y_IN = 63;
    public static double RESET_RED_HEADING_DEG = -90.0;

    // BLUE alliance reset position (inches)
    public static double RESET_BLUE_X_IN = 14.5;
    public static double RESET_BLUE_Y_IN = -63;
    public static double RESET_BLUE_HEADING_DEG = 90.0;
    public static double CORNER_RESET_HOLD_S = 0.5;
    // true  = snap to the nearest 90 deg of the current Pinpoint heading (only if its frame already matches the field)
    // false = use the fixed heading below for your alliance
    public static boolean CORNER_SNAP_HEADING = false;
    public static double CORNER_HEADING_RED_DEG = 0.0;    // robot BACK in the red-side corner, facing +X
    public static double CORNER_HEADING_BLUE_DEG = 180.0; // robot BACK in the blue-side corner, facing -X
    // Used when the pose is not trustworthy yet (+1/-1 = which side of the field the corner is on)
    public static int CORNER_DEFAULT_RED_SX = -1;
    public static int CORNER_DEFAULT_RED_SY = -1;  // red garden corner (audience side)
    public static int CORNER_DEFAULT_BLUE_SX = 1;
    public static int CORNER_DEFAULT_BLUE_SY = 1;  // blue garden corner (far side)

    // =========================================================
    // DRIVE SPEED CALIBRATION  (measured by Odom Tuner page 2: speed / power)
    // =========================================================
    public static double AXIAL_SPEED_PER_POWER = 73.9;   // in/s at 1.0 forward power
    public static double LATERAL_SPEED_PER_POWER = 50.8; // in/s at 1.0 strafe power
    public static double ANGULAR_SPEED_PER_POWER = 6.52;  // rad/s at 1.0 yaw power
    public static double VEL_FILTER_ALPHA = 0.35;        // 1 = no smoothing

    // =========================================================
    // DRIVE ASSIST  (compensation + drift watchdog)
    // =========================================================
    public static boolean ASSIST_DEFAULT_ON = true;
    public static boolean NORMALIZE_DRIVE_POWERS = true;
    public static double COMP_KP_IDLE = 0.8;      // stick neutral on an axis: counter-power per unit of unwanted speed
    public static double COMP_KP_DRIVE = 0.25;    // stick active: velocity-tracking gain
    public static double COMP_MAX_IDLE = 0.25;
    public static double COMP_MAX_DRIVE = 0.12;
    public static double CMD_DEADBAND = 0.04;     // |stick| below this counts as "not asking for movement"
    public static double VEL_DEADBAND_INPS = 1.0; // ignore speeds below this (sensor noise)
    public static double ANG_DEADBAND_RADPS = 0.05;
    public static double COMP_ROTATION_GATE_RADPS = 2.0; // no idle strafe-comp while spinning faster than this
    public static double DRIFT_SPEED_THRESH_INPS = 12.0;  // unwanted speed that counts as "drifting"
    public static double DRIFT_ANG_THRESH_RADPS = 0.15;
    public static double DRIFT_CONFIRM_S = 3;   // drifting this long -> status YELLOW
    public static double DRIFT_FAIL_S = 200.0;      // still drifting after this long -> give up, fall back to manual

    // =========================================================
    // AUTO NAVIGATION (follower)
    // =========================================================
    public static double NAV_MAX_SPEED_INPS = 45.0;
    public static double NAV_MIN_SPEED_INPS = 6.0;
    public static double NAV_DECEL_INPS2 = 70.0;
    public static double NAV_MAX_ANG_RADPS = 3.0;
    public static double NAV_MIN_ANG_RADPS = 0.4;
    public static double NAV_HEADING_KP = 3.0;     // rad/s per rad of heading error
    public static double NAV_OUTPUT_MAX = 0.8;     // cap on commanded power
    public static double POS_TOL_IN = 1.5;
    public static double HEADING_TOL_DEG = 3.0;
    public static double WAYPOINT_TOL_IN = 6.0;
    public static double PATH_CLEARANCE_IN = 2.0;  // extra gap around the hive structure
    public static double NAV_LEG_TIMEOUT_S = 8.0;
    public static double NAV_STICK_OVERRIDE = 0.6; // driver stick past this cancels auto-nav
    public static double DOCK_SPEED_INPS = 14.0;
    public static double DOCK_TIMEOUT_S = 3.0;
    public static boolean AUTO_REPEAT = true;      // keep cycling flower->shoot while the button is held

    // =========================================================
    // FLOWERS
    // =========================================================
    // Flowers sit |FLOWER_ALONG_IN| from the field centre along their wall (from the spec: on the tile seams).
    //   F0 (-A,+72)  F1 (+72,+A)  F2 (-72,-A)  F3 (+A,-72)
    public static double FLOWER_ALONG_IN = 24.0;
    public static double FLOWER_DOCK_DIST_IN = 15.1;     // wall -> robot centre when docked   (tuner page 5)
    public static double FLOWER_APPROACH_DIST_IN = 30.0; // wall -> robot centre for the lead-in point
    public static double FLOWER_TANGENT_OFFSET_IN = -12; // slide along the wall to line the mechanism up (page 5)
    public static double FLOWER_SIDE_OFFSET_DEG = 0.0;   // which side of the robot the flower mechanism is on:
    // 0 front, 90 left, 180 back, -90 right   (page 5)
    public static double FLOWER_COLLECT_S = 1.5;
    public static double FLOWER_RETRACT_S = 1.0;
    public static double FLOWER_COLLECT_POWER = 0.3;
    public static boolean FLOWER_0_ENABLED = true;
    public static boolean FLOWER_1_ENABLED = true;
    public static boolean FLOWER_2_ENABLED = true;
    public static boolean FLOWER_3_ENABLED = true;

    public static boolean flowerEnabled(int i) {
        switch (i) {
            case 0: return FLOWER_0_ENABLED;
            case 1: return FLOWER_1_ENABLED;
            case 2: return FLOWER_2_ENABLED;
            default: return FLOWER_3_ENABLED;
        }
    }

    // =========================================================
    // SHOOTING SPOTS  (robot centre; heading is computed to face the cell)
    // Defaults are a geometric guess (about 49 in. horizontal from the cell, toward your alliance wall).
    // Overwrite them with what tuner page 4 captures.
    // =========================================================
    public static double SHOOT_RED_SCORING_X = -44.75;
    public static double SHOOT_RED_SCORING_Y = 52.4;
    public static double SHOOT_RED_AUDIENCE_X = -44.75;
    public static double SHOOT_RED_AUDIENCE_Y = -52.4;
    public static double SHOOT_BLUE_SCORING_X = 44.75;
    public static double SHOOT_BLUE_SCORING_Y = 52.4;
    public static double SHOOT_BLUE_AUDIENCE_X = 44.75;
    public static double SHOOT_BLUE_AUDIENCE_Y = -52.4;
    public static double SHOOT_HEADING_OFFSET_DEG = 0.0; // robot heading relative to "facing the cell" (180 = shooter on the back)

    // Limelight takes over from odometry once it has seen an allowed target this many loops in a row
    // while the robot is within this distance of the shooting spot.
    public static int LL_OVERRIDE_FRAMES = 3;
    public static double LL_OVERRIDE_MAX_DIST_IN = 70.0;
    public static double SHOOT_FEED_TIME_S = 2.5;
    public static double SHOOT_AIM_TIMEOUT_S = 7.0;

    // =========================================================
    // LIMELIGHT TILT SERVO (keeps the target's ty where we want it)
    // =========================================================
    public static boolean LL_SERVO_TRACK = false;
    public static double LL_SERVO_HOME = 0.15;          // was "position" in FlightPathTesting
    public static double LL_SERVO_MIN = 0.05;
    public static double LL_SERVO_MAX = 0.45;
    public static double LL_TY_TARGET_DEG = 2.15;       // same as LOCK_TY_TARGET_DEG in limelight.py
    public static double LL_TY_DEADBAND_DEG = 0.6;
    // Signed: how many degrees ty changes per 1.0 of servo travel. Measure on tuner page 4 (X button).
    public static double LL_TY_DEG_PER_SERVO_UNIT = -250.0;
    public static double LL_SERVO_GAIN = 0.5;           // fraction of the error corrected each loop
    public static double LL_SERVO_MAX_STEP = 0.01;      // max servo move per loop
    public static boolean LL_SEARCH_ENABLED = true;     // sweep while driving to a shot and nothing is visible
    public static double LL_SEARCH_PERIOD_S = 3.0;

    // =========================================================
    // LEDS
    // =========================================================
    public static double LED_BLINK_HZ = 2.0;
}
