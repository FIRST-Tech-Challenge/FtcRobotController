package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.LauncherConfig;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotConstants;

/*
 * Shared setup and step helpers for autonomous routines.
 *
 * To write an auto: extend this class and fill in runRoutine() with steps like
 *     robot.launcher.spinUp();                 // start the flywheel right away
 *     if (scanForTip(minId, maxId)) shoot();  // scan runs while the flywheel spins up
 *     else robot.launcher.stopFlywheel();
 *     driveInches(24, RobotConstants.AUTO_POWER);
 *     turnToDegrees(90, RobotConstants.AUTO_POWER);
 *
 * shoot() is the same as SimpleShootTest: wait until the flywheel has spun SPINUP_SECONDS,
 * then open the gate and run the intake + transfer for SHOOT_TIME.
 *
 * Alliance delay: set AUTO_START_DELAY_SECONDS in RobotConstants.
 */
public abstract class AutoBase extends LinearOpMode {

    protected Robot robot;
    protected DcMotorEx flower;

    private final ElapsedTime matchTimer = new ElapsedTime();
    private String step = "init";
    private String lastShot = "none";

    /** Each auto puts its steps here. */
    protected abstract void runRoutine();

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap, telemetry);
        telemetry = robot.telemetry; // our lines go to the Driver Hub and Dashboard too
        robot.init();
        brakeFlower();

        try {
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
                setStep(String.format("done at %.1fs", matchTimer.seconds()));
            }
        } finally {
            robot.stop();
            if (flower != null) {
                flower.setPower(0);
            }
            telemetry.update(); // send the last log lines to Dashboard
        }
    }

    // ---- Steps ----

    /** Drive in a straight line. Positive power is forward, negative is backward. */
    protected void driveInches(double inches, double power) {
        setStep(String.format("driveInches(%.0f, %.2f)", inches, power));
        robot.update();
        double startX = robot.odo.getXInches();
        double startY = robot.odo.getYInches();

        while (opModeIsActive() && distanceFrom(startX, startY) < inches) {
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

        while (opModeIsActive() && (turnLeft
                ? robot.odo.getHeadingDegrees() < targetDegrees
                : robot.odo.getHeadingDegrees() > targetDegrees)) {
            robot.drive.drive(0, 0, turnLeft ? -power : power); // positive turn is clockwise
            tick();
        }
        stopAndPause();
    }

    /** Drive for a set time, for example to push into a wall. */
    protected void driveSeconds(double seconds, double power) {
        setStep(String.format("driveSeconds(%.2f, %.2f)", seconds, power));
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            robot.drive.drive(power, 0, 0);
            tick();
        }
        stopAndPause();
    }

    /** Wait while the robot keeps updating (telemetry, odometry). */
    protected void waitSeconds(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            tick();
        }
    }

    /**
     * Look for a tag between minId and maxId for up to LauncherConfig.SCAN_TIME seconds.
     * True means the hive is tipped.
     */
    protected boolean scanForTip(int minId, int maxId) {
        return scanForTip(minId, maxId, LauncherConfig.SCAN_TIME);
    }

    /** Same as above, but look for up to scanSeconds. */
    protected boolean scanForTip(int minId, int maxId, double scanSeconds) {
        setStep(String.format("scanForTip(%d-%d, %.0fs)", minId, maxId, scanSeconds));
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < scanSeconds) {
            if (robot.vision.isHiveTipped(minId, maxId)) {
                log(String.format("Hive tipped: saw tag %d-%d after %.1fs", minId, maxId, timer.seconds()));
                return true;
            }
            telemetry.addData("Scan", "%.1fs left", scanSeconds - timer.seconds());
            tick();
        }
        log("Hive not tipped: no tag " + minId + "-" + maxId);
        return false;
    }

    /**
     * Shoot all 4 preloaded balls, the same way as SimpleShootTest.
     * Waits until the flywheel has been spinning SPINUP_SECONDS (counted from spinUp(), so
     * time spent scanning counts), then opens the gate and runs the intake + transfer for SHOOT_TIME.
     * Turns the flywheel, intake and transfer off at the end.
     */
    protected void shoot() {
        setStep("shoot: spin up");
        robot.launcher.spinUp(); // does nothing if it's already spinning
        while (opModeIsActive() && robot.launcher.spinSeconds() < LauncherConfig.SPINUP_SECONDS) {
            tick();
        }

        lastShot = String.format("gate opened at %.0f / %.0f after %.1fs spin",
                robot.launcher.getVelocity(), LauncherConfig.TARGET_VELOCITY, robot.launcher.spinSeconds());
        log("Shot: " + lastShot);

        setStep("shoot: feeding");
        robot.launcher.feed(); // opens the gate
        robot.intake.on();     // intake + transfer push the balls into the flywheel
        waitSeconds(LauncherConfig.SHOOT_TIME);

        robot.launcher.stopFlywheel();
        robot.launcher.retractFeeder();
        robot.intake.off();
    }

    // ---- Helpers ----

    /**
     * The flower works like a gate. Brake + FLOWER_HOLD_POWER keeps it held up during auto.
     * Called automatically during INIT and every loop in tick(), and can also be called
     * directly from each auto routine.
     */
    protected void brakeFlower() {
        if (flower == null) {
            flower = hardwareMap.tryGet(DcMotorEx.class, RobotConstants.FLOWER_MOTOR);
            if (flower == null) {
                log("Flower not in config, skipped hold");
                return;
            }
            flower.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            flower.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            log(String.format("Flower OK (brake, hold=%.2f)", LauncherConfig.FLOWER_HOLD_POWER));
        }
        flower.setPower(LauncherConfig.FLOWER_HOLD_POWER);
    }

    private double distanceFrom(double startX, double startY) {
        return Math.hypot(robot.odo.getXInches() - startX, robot.odo.getYInches() - startY);
    }

    /** One pass of the loop: keep flower held, show match time, and update subsystems. */
    private void tick() {
        if (flower != null) {
            flower.setPower(LauncherConfig.FLOWER_HOLD_POWER);
            telemetry.addData("Flower", "power=%.2f, current=%.0f mA",
                    flower.getPower(), flower.getCurrent(CurrentUnit.MILLIAMPS));
        } else {
            telemetry.addData("Flower", "NOT FOUND (%s)", RobotConstants.FLOWER_MOTOR);
        }
        telemetry.addData("Step", step);
        telemetry.addData("Match time", "%.1f s", matchTimer.seconds());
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
