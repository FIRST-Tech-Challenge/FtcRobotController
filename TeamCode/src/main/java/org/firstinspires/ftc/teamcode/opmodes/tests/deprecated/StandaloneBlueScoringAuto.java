package org.firstinspires.ftc.teamcode.opmodes.tests.deprecated;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.List;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.LauncherConfig;
import org.firstinspires.ftc.teamcode.RobotConstants;

// Blue Scoring shooting test. Doesn't drive, just shoots from the starting spot.
// Put the robot facing the tags with 4 balls loaded.
// Flywheel, intake and transfer all start at the beginning and stay on.
// Looks for a blue scoring tag, waits for the flywheel to settle, then opens the gate.
// Tune everything in Dashboard under LauncherConfig.
@Autonomous(name = "Standalone Blue Scoring", group = "test")
@Disabled
public class StandaloneBlueScoringAuto extends LinearOpMode {

    private static final double LIMELIGHT_TILT = 0.15;  // camera tilt servo position (same as teleop)
    private static final double MAX_STALENESS_MS = 150; // ignore Limelight frames older than this

    // Hardware
    private DcMotorEx launcher, intake, transfer;
    private Servo feeder, limelightServo;
    private Limelight3A limelight;
    private VoltageSensor battery;
    private List<LynxModule> hubs;

    // State
    private boolean spinning = false;
    private String step = "init";
    private String result = "none";
    private double velocity = 0; // read once per loop in update(), use this everywhere
    private int steadyChecks = 0; // loops in a row inside STEADY_TOLERANCE
    private int bestStreak = 0;   // longest run of steady checks while waiting to fire
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime spinTimer = new ElapsedTime();
    // last PIDF sent to the hub, so we only send it again when Dashboard changes it
    private double sentP = Double.NaN, sentI, sentD, sentF;

    // Shot measurements (shown in telemetry)
    private double peakVelocity = 0;   // highest speed since spin-up started
    private double velocityAtFire = 0; // speed when the gate opened
    private double minDuringShot = 0;  // lowest speed while balls were going through
    private double secondsToSteady = 0;

    @Override
    public void runOpMode() {
        // Telemetry goes to the Driver Hub and FTC Dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        mapHardware();

        // Show live values during init so you can check the tags and battery before starting
        while (opModeInInit()) {
            step = "init";
            update();
        }

        if (opModeIsActive()) {
            // flywheel, intake and transfer all start right away and stay on,
            // so everything is settled under load. Shooting only opens the gate.
            spinning = true;
            spinTimer.reset();
            intake.setPower(LauncherConfig.FEED_INTAKE_POWER);
            transfer.setPower(LauncherConfig.TRANSFER_POWER);
            if (scanForBlueScoring()) {
                shoot();
            } else {
                result = "NO TAG";
            }
        }

        // Turn everything off, then keep showing the final numbers until Stop is pressed
        stopEverything();
        step = "done";
        while (opModeIsActive()) {
            update();
        }
        limelight.stop();
    }

    // ---- Hardware (names have to match the robot config) ----

    private void mapHardware() {
        // one bulk read per loop instead of a separate hub call for every getVelocity()
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // launcher = flywheel, intake = front roller, transfer = carries balls up to the gate
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");

        // feeder = gate in front of the flywheel, limelightservo = camera tilt
        feeder = hardwareMap.get(Servo.class, "feeder");
        limelightServo = hardwareMap.get(Servo.class, "limelightservo");

        // Camera and the hub's battery voltage sensor
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        battery = hardwareMap.voltageSensor.iterator().next();

        // Launcher is reversed, holds speed with encoder + PIDF, and coasts when stopped
        launcher.setDirection(DcMotor.Direction.REVERSE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Gate closed so the 4 preloaded balls stay put until we shoot
        feeder.setPosition(LauncherConfig.FEEDER_REST_POS);
        limelightServo.setPosition(LIMELIGHT_TILT);

        // Pipeline 0 = AprilTags, same as BlueScoring / Vision subsystem
        limelight.pipelineSwitch(0);
        limelight.start();
    }

    private void stopEverything() {
        spinning = false;
        launcher.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
        feeder.setPosition(LauncherConfig.FEEDER_REST_POS);
    }

    // ---- Scan and shoot ----

    // Look for up to SCAN_TIME seconds. True means a Blue Scoring tag is in view (hive tipped).
    private boolean scanForBlueScoring() {
        step = "scanning";
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < LauncherConfig.SCAN_TIME) {
            update();
            if (seesBlueScoring()) return true;
        }
        return false;
    }

    private void shoot() {
        // wait until the flywheel has run at least MIN_SPINUP_TIME and has been inside
        // STEADY_TOLERANCE for STEADY_CHECKS loops in a row (any miss starts the count over)
        step = "waiting for steady flywheel";
        bestStreak = 0;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < LauncherConfig.STEADY_TIMEOUT
                && !(spinTimer.seconds() >= LauncherConfig.MIN_SPINUP_TIME
                     && steadyChecks >= LauncherConfig.STEADY_CHECKS)) {
            update();
            bestStreak = Math.max(bestStreak, steadyChecks);
        }
        secondsToSteady = t.seconds();

        if (steadyChecks >= LauncherConfig.STEADY_CHECKS) {
            result = "STEADY";
        } else {
            // flywheel never held speed long enough, still fire so the run finishes
            result = String.format("TIMEOUT - never stabilized (best %d / %d checks)",
                    bestStreak, LauncherConfig.STEADY_CHECKS);
            RobotLog.ww("StandaloneBlueScoring",
                    "Flywheel never stabilized: best %d/%d checks in %.1fs, velocity %.0f target %.0f tol %.0f",
                    bestStreak, LauncherConfig.STEADY_CHECKS, secondsToSteady, velocity,
                    LauncherConfig.TARGET_VELOCITY, LauncherConfig.STEADY_TOLERANCE);
        }

        // only thing that changes: open the gate, then wait SHOOT_TIME for the balls to go through
        step = "shooting";
        velocityAtFire = velocity;
        minDuringShot = velocityAtFire;
        feeder.setPosition(LauncherConfig.FEEDER_FEED_POS);

        t.reset();
        while (opModeIsActive() && t.seconds() < LauncherConfig.SHOOT_TIME) {
            update();
            minDuringShot = Math.min(minDuringShot, velocity);
        }
    }

    // same check as Vision.isHiveTipped()
    private boolean seesBlueScoring() {
        LLResult r = limelight.getLatestResult();
        if (r == null || !r.isValid() || r.getStaleness() >= MAX_STALENESS_MS) return false;
        for (LLResultTypes.FiducialResult tag : r.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id >= RobotConstants.TAG_BLUE_SCORING_MIN && id <= RobotConstants.TAG_BLUE_SCORING_MAX) {
                return true;
            }
        }
        return false;
    }

    // ---- Runs every loop ----

    private void update() {
        // fresh sensor data for this loop
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
        velocity = launcher.getVelocity();

        // only send PIDF when it changes in Dashboard
        if (LauncherConfig.KP != sentP || LauncherConfig.KI != sentI
                || LauncherConfig.KD != sentD || LauncherConfig.KF != sentF) {
            launcher.setVelocityPIDFCoefficients(LauncherConfig.KP, LauncherConfig.KI,
                    LauncherConfig.KD, LauncherConfig.KF);
            sentP = LauncherConfig.KP;
            sentI = LauncherConfig.KI;
            sentD = LauncherConfig.KD;
            sentF = LauncherConfig.KF;
        }

        double target = spinning ? LauncherConfig.TARGET_VELOCITY : 0;
        if (spinning) {
            launcher.setVelocity(LauncherConfig.TARGET_VELOCITY);
            peakVelocity = Math.max(peakVelocity, velocity);
        }

        // how long we've been inside tolerance without leaving it
        // loops in a row inside tolerance, back to 0 on any miss
        if (spinning && Math.abs(velocity - LauncherConfig.TARGET_VELOCITY) <= LauncherConfig.STEADY_TOLERANCE) {
            steadyChecks++;
        } else {
            steadyChecks = 0;
        }

        telemetry.addData("Step", step);
        telemetry.addData("Result", result);
        telemetry.addData("Tags seen", visibleTagIds());
        telemetry.addData("PIDF in use", "P %.1f  I %.1f  D %.1f  F %.1f",
                LauncherConfig.KP, LauncherConfig.KI, LauncherConfig.KD, LauncherConfig.KF);

        // numbers only so Dashboard can graph them (velocity is ticks/sec)
        telemetry.addData("Flywheel velocity", velocity);
        telemetry.addData("Flywheel target", target);
        telemetry.addData("Flywheel error", target - velocity);
        telemetry.addData("Flywheel peak", peakVelocity);
        telemetry.addData("Overshoot", Math.max(0, peakVelocity - LauncherConfig.TARGET_VELOCITY));
        telemetry.addData("Velocity at fire", velocityAtFire);
        telemetry.addData("Min during shot", minDuringShot);
        telemetry.addData("Seconds to steady", secondsToSteady);
        telemetry.addData("Spin time (s)", spinning ? spinTimer.seconds() : 0);
        telemetry.addData("Steady checks", steadyChecks);
        telemetry.addData("Best streak", bestStreak);
        telemetry.addData("Launcher current (A)", launcher.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Intake current (A)", intake.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Transfer current (A)", transfer.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Battery (V)", battery.getVoltage());
        telemetry.addData("Loop (ms)", loopTimer.milliseconds());
        telemetry.update();
        loopTimer.reset();
    }

    // Every tag ID the Limelight sees right now, for telemetry.
    private String visibleTagIds() {
        LLResult r = limelight.getLatestResult();
        if (r == null || !r.isValid()) return "none";
        StringBuilder ids = new StringBuilder();
        for (LLResultTypes.FiducialResult tag : r.getFiducialResults()) {
            if (ids.length() > 0) ids.append(", ");
            ids.append(tag.getFiducialId());
        }
        return ids.length() > 0 ? ids.toString() : "none";
    }
}
