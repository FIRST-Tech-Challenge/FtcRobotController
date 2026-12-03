package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.LauncherConfig;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotConstants;

/*
 * Shared setup and step helpers for autonomous routines.
 *
 * To write an auto: extend this class and fill in runRoutine() with steps like
 *     driveInches(24, RobotConstants.AUTO_POWER);
 *     turnToDegrees(90, RobotConstants.AUTO_POWER);
 *     shoot();
 *
 * Hive tipped check: robot.vision.isHiveTipped(minId, maxId), using one of the
 * RobotConstants.TAG_*_SCORING/AUDIENCE_MIN/MAX ranges for your alliance, then pick a plan.
 *
 * Safety: after AUTO_OVERDRIVE_SECONDS the remaining steps are skipped and
 * onOverdrive() runs instead (stop, or park).
 *
 * Alliance delay: set AUTO_START_DELAY_SECONDS in RobotConstants.
 * Time left: secondsLeft() tells a routine how much of the 30 seconds remains.
 *
 * TODO features to add:
 *  - Work out where we ended up (robot.odo pose) so we know how to get to park.
 *  - Park in the right zone: each auto gets a parkInZone() and overrides onOverdrive() to call it.
 *  - Use secondsLeft() to skip shooting and go park when time is short.
 */
public abstract class AutoBase extends LinearOpMode {

    protected Robot robot;

    private final ElapsedTime matchTimer = new ElapsedTime();
    private boolean overdriveRunning = false;
    private String step = "init";
    private String lastShot = "none";

    /** Each auto puts its steps here. */
    protected abstract void runRoutine();

    /** Runs if time ran out before the routine finished. TODO: park. */
    protected void onOverdrive() {
        robot.drive.drive(0, 0, 0);
    }

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap, telemetry);
        telemetry = robot.telemetry; // our lines go to the Driver Hub and Dashboard too
        robot.init();

        // Live telemetry during INIT so you can check pose, tags and warnings before START.
        setStep("waiting for START");
        while (opModeInInit()) {
            telemetry.addData("Status", "INIT done. Keep the robot still.");
            tick();
        }
        matchTimer.reset();

        if (opModeIsActive()) {
            setStep("start delay");
            waitSeconds(RobotConstants.AUTO_START_DELAY_SECONDS); // alliance delay
            runRoutine();

            if (timeIsUp()) {
                overdriveRunning = true; // lets the steps in onOverdrive() run
                setStep("overdrive");
                onOverdrive();
            }
            setStep(String.format("done at %.1fs", matchTimer.seconds()));
        }

        robot.stop();
        telemetry.update(); // send the last log lines to Dashboard
    }

    // ---- Steps ----

    /** Drive in a straight line. Positive power is forward, negative is backward. */
    protected void driveInches(double inches, double power) {
        setStep(String.format("driveInches(%.0f, %.2f)", inches, power));
        robot.update();
        double startX = robot.odo.getXInches();
        double startY = robot.odo.getYInches();


        while (!shouldStop() && distanceFrom(startX, startY) < inches) {
            robot.drive.drive(power, 0, 0);
            tick();
        }
        stopAndPause();
    }

    /** Turn until the heading passes the target. 0 is straight ahead, positive is left. */
    protected void turnToDegrees(double targetDegrees, double power) {
        setStep(String.format("turnToDegrees(%.0f, %.2f)", targetDegrees, power));
        robot.update();
        boolean turnLeft = targetDegrees > robot.odo.getHeadingDegrees();

        while (!shouldStop() && (turnLeft
                ? robot.odo.getHeadingDegrees() < targetDegrees
                : robot.odo.getHeadingDegrees() > targetDegrees)) {
            robot.drive.drive(0, 0, turnLeft ? -power : power); // positive turn is clockwise
            tick();
        }
        stopAndPause();
    }

    /** Drive for a set time, for example to push into a wall. */
    protected void driveSeconds(double seconds, double power) {
        setStep(String.format("driveSeconds(%.1f, %.2f)", seconds, power));
        ElapsedTime timer = new ElapsedTime();
        while (!shouldStop() && timer.seconds() < seconds) {
            robot.drive.drive(power, 0, 0);
            tick();
        }
        stopAndPause();
    }

    /** Wait while the robot keeps updating (telemetry, odometry). */
    protected void waitSeconds(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (!shouldStop() && timer.seconds() < seconds) {
            tick();
        }
    }

    /** Seconds left in the autonomous period. */
    protected double secondsLeft() {
        return RobotConstants.AUTO_PERIOD_SECONDS - matchTimer.seconds();
    }

    /**
     * Look for a tag between minId and maxId for up to LauncherConfig.SCAN_TIME seconds.
     * True means the hive is tipped.
     */
    protected boolean scanForTip(int minId, int maxId) {
        setStep(String.format("scanForTip(%d-%d)", minId, maxId));
        ElapsedTime timer = new ElapsedTime();
        while (!shouldStop() && timer.seconds() < LauncherConfig.SCAN_TIME) {
            if (robot.vision.isHiveTipped(minId, maxId)) {
                log(String.format("Hive tipped: saw tag %d-%d after %.1fs", minId, maxId, timer.seconds()));
                return true;
            }
            telemetry.addData("Scan", "%.1fs left", LauncherConfig.SCAN_TIME - timer.seconds());
            tick();
        }
        log("Hive not tipped: no tag " + minId + "-" + maxId);
        return false;
    }

    /**
     * Shoot all the preloaded balls the same way the teleop auto-aim does: flywheel at
     * TARGET_VELOCITY, then open the gate and run the intake together for SHOOT_TIME.
     * Waits up to READY_TIMEOUT for the flywheel first (it is usually ready from spinUp() at the start).
     * Skipped if it's time to park. Turns the flywheel and intake off at the end.
     */
    protected void shoot() {
        if (timeToPark()) {
            log(String.format("Shoot skipped: %.1fs left, time to park", secondsLeft()));
            return;
        }
        setStep("shoot: spin up");
        robot.launcher.spinUp(); // safe if already spinning

        ElapsedTime readyTimer = new ElapsedTime();
        while (!shouldStop() && !robot.launcher.isReady()
                && readyTimer.seconds() < LauncherConfig.READY_TIMEOUT) {
            tick();
        }
        lastShot = String.format("%s at %.0f/%.0f, waited %.1fs",
                robot.launcher.isReady() ? "READY" : "TIMEOUT", robot.launcher.getVelocity(),
                LauncherConfig.TARGET_VELOCITY, readyTimer.seconds());
        log("Shot: " + lastShot);

        setStep("shoot: feeding");
        robot.launcher.feed(); // opens the gate
        waitSeconds(LauncherConfig.GATE_OPEN_DELAY);
        robot.intake.on();     // pushes the balls into the flywheel
        waitSeconds(LauncherConfig.SHOOT_TIME);

        robot.launcher.stopFlywheel();
        robot.launcher.retractFeeder();
        robot.intake.off();
    }

    // ---- Helpers ----

    private double distanceFrom(double startX, double startY) {
        return Math.hypot(robot.odo.getXInches() - startX, robot.odo.getYInches() - startY);
    }

    private boolean timeToPark() {
        return secondsLeft() <= LauncherConfig.PARK_TIME;
    }

    private boolean shouldStop() {
        return !opModeIsActive() || timeIsUp();
    }

    private boolean timeIsUp() {
        return !overdriveRunning && matchTimer.seconds() >= RobotConstants.AUTO_OVERDRIVE_SECONDS;
    }

    /** One pass of the loop: show the match time and let every subsystem update. */
    private void tick() {
        telemetry.addData("Step", step);
        telemetry.addData("Match time", "%.1f (%.1f left)", matchTimer.seconds(), secondsLeft());
        telemetry.addData("Last shot", lastShot);
        robot.update();
    }

    /** Shows the current step on screen and adds it to the log. */
    private void setStep(String name) {
        step = name;
        log(name);
    }

    /** A line that stays in the log on the Driver Hub and Dashboard, and in the robot log file. */
    private void log(String message) {
        RobotLog.ii("Auto", message);
        telemetry.log().add(message);
    }

    private void stopAndPause() {
        robot.drive.drive(0, 0, 0);
        robot.update();
        sleep(RobotConstants.AUTO_PAUSE_MS);
    }
}
