package org.firstinspires.ftc.teamcode.aim;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * The auto aim as static methods, for autonomous (or any OpMode).
 *
 * It does the same as the Auto Aim TeleOp without the driving: turret on the goal, flywheel and
 * hood set for the distance (with the saved calibration), shoot-on-the-move, scoring zone, and
 * a gate that opens only when a shot is predicted to go in.
 *
 * Usage in a LinearOpMode:
 *
 *     AutoAimRunner.init(hardwareMap, true, 7.0875, 8.75, 90);   // red, start pose, BEFORE waitForStart()
 *     waitForStart();
 *     while (opModeIsActive()) {
 *         AutoAimRunner.update(wantToShoot);                     // EVERY loop, first thing
 *         // ... your path following / other code ...
 *         if (AutoAimRunner.isReady()) { ... }                    // optional: a shot would go in now
 *     }
 *     AutoAimRunner.stop();
 *
 * Notes:
 *  - Call init() in EVERY OpMode that uses it: static fields survive between OpModes, but the
 *    hardware objects from an earlier OpMode do not work any more.
 *  - Line the turret up on its zero mark before init(), as in the TeleOp.
 *  - The start pose must be in the same field coordinates as the goal (AutoAimTeleOp.RED_GOAL_X...).
 *  - This reads the Pinpoint itself. If your path follower also uses the Pinpoint, both read the
 *    same position; just don't let the two set DIFFERENT start poses.
 *  - Bulk reads: if your OpMode sets LynxModule.BulkCachingMode.MANUAL, clear the cache
 *    (hub.clearBulkCache()) at the top of every loop, before update(). AUTO or OFF need nothing.
 */
public final class AutoAimRunner {

    private static AutoAim aim;
    private static Feeder feeder;
    private static String calibrationMessage = "";

    private AutoAimRunner() {}

    /**
     * Set up the turret, flywheel, hood, feeder and Pinpoint, load the saved calibration, and set
     * the start pose. Call once, during INIT.
     *
     * @param red             true = red goal, false = blue goal
     * @param startX, startY  robot start position, inches (field coordinates)
     * @param startHeadingDeg robot start heading, degrees (0 = facing field +x)
     */
    public static void init(HardwareMap hw, boolean red,
                            double startX, double startY, double startHeadingDeg) {
        calibrationMessage = AimCalibration.load();
        ShotModel.speedTrim = 1.0;
        aim = new AutoAim(hw);
        aim.loc.configure();
        aim.loc.setPose(startX, startY, startHeadingDeg);
        if (red) aim.setGoal(AutoAimTeleOp.RED_GOAL_X, AutoAimTeleOp.RED_GOAL_Y, AutoAimTeleOp.GOAL_Z);
        else     aim.setGoal(AutoAimTeleOp.BLUE_GOAL_X, AutoAimTeleOp.BLUE_GOAL_Y, AutoAimTeleOp.GOAL_Z);
        feeder = new Feeder(hw);
    }

    /**
     * Run the auto aim once. Call every loop.
     *
     * @param shoot true = run the transfer and fire each ball as soon as it is predicted to go in;
     *              false = just keep aiming and the flywheel spun up, gate closed, transfer off
     * @return true if the gate is open this loop (a ball is being fired)
     */
    public static boolean update(boolean shoot) {
        return update(shoot, shoot ? AimConfig.TRANSFER_POWER : 0);
    }

    /**
     * Same, with your own transfer power, e.g. to intake while aiming
     * (+ = intake / toward the flywheel, - = reverse). The gate still opens only if shoot is true
     * AND the shot is ready.
     */
    public static boolean update(boolean shoot, double transferPower) {
        check();
        aim.update();
        boolean fire = shoot && aim.inZone() && aim.readyToFire();
        feeder.set(transferPower, fire);
        return fire;
    }

    /** Turn the aiming on or off (off: turret holds, flywheel stops). On after init(). */
    public static void setEnabled(boolean on) {
        check();
        aim.setEnabled(on);
    }

    /** True if a ball fired now is predicted to go in. */
    public static boolean isReady() {
        return aim != null && aim.inZone() && aim.readyToFire();
    }

    /** True if the robot is somewhere a shot can go in. */
    public static boolean inZone() {
        return aim != null && aim.inZone();
    }

    /** Robot pose from the Pinpoint (x, y in inches, heading in radians), updated by update(). */
    public static double x()          { check(); return aim.loc.x; }
    public static double y()          { check(); return aim.loc.y; }
    public static double headingRad() { check(); return aim.loc.headingRad; }

    /** Re-set the pose, e.g. if your path follower knows it better. Same field coordinates. */
    public static void setPose(double xIn, double yIn, double headingDeg) {
        check();
        aim.loc.setPose(xIn, yIn, headingDeg);
    }

    /** The underlying AutoAim, for anything not covered here. */
    public static AutoAim get() {
        check();
        return aim;
    }

    public static void addTelemetry(Telemetry t) {
        if (aim == null) return;
        t.addData("Calibration", calibrationMessage);
        aim.addTelemetry(t);
    }

    /** Stop the turret, flywheel and transfer, and close the gate. */
    public static void stop() {
        if (aim != null) aim.stop();
        if (feeder != null) feeder.stop();
    }

    private static void check() {
        if (aim == null) throw new IllegalStateException("Call AutoAimRunner.init(hardwareMap, ...) first");
    }
}
