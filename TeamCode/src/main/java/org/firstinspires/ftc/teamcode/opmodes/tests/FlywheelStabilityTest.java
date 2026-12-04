package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.LauncherConfig;

import java.util.List;
import java.util.Locale;

/*
 * Flywheel-only diagnostic. No driving, no tags, no balls, gate stays closed.
 * START spins the flywheel to TARGET_VELOCITY and samples it every STABILITY_SAMPLE_MS
 * until STOP. Turn STABILITY_INTAKE_ON / STABILITY_TRANSFER_ON
 * on in Dashboard to compare the flywheel alone against the flywheel with the feed motors loading the battery.
 *
 * Every sample goes to Dashboard and to the robot log as a CSV row (tag FlywheelData).
 * Config changes and the end-of-run summary go to the robot log under FlywheelEvent.
 * Capture on a laptop connected to the robot Wi-Fi:
 *   adb connect 192.168.43.1:5555
 *   adb -s 192.168.43.1:5555 logcat -T 1 -v raw -s FlywheelData:I > flywheel_test.csv
 *
 * Runs until STOP. On the Driver Hub, turn off the 30 second auto timer before INIT.
 */
@Autonomous(name = "Flywheel Stability Test", group = "Test")
public class FlywheelStabilityTest extends LinearOpMode {

    private static final String DATA_TAG = "FlywheelData";
    private static final String EVENT_TAG = "FlywheelEvent";
    // loop_ms is the previous sample's work time (reads + log + telemetry), so it shows logging overhead
    private static final String HEADER = "run_id,sequence,elapsed_ms,target_ticks_s,actual_ticks_s,"
            + "error_ticks_s,acceleration_ticks_s2,peak_ticks_s,battery_v,launcher_amps,intake_amps,"
            + "transfer_amps,kp,ki,kd,kf,intake_enabled,transfer_enabled,loop_ms";

    private DcMotorEx launcher, intake, transfer;
    private VoltageSensor battery;
    private List<LynxModule> hubs;

    private long runId;

    // Last config sent to the hardware; a change re-sends it and restarts the measurements
    private double sentP = Double.NaN, sentI, sentD, sentF, sentTarget, sentIntakePower, sentTransferPower;
    private boolean sentIntakeOn, sentTransferOn;

    // Measurements since the last config change
    private long segmentStartNs;
    private double peak;
    private double t10Ms, t90Ms;        // first time at 10% and 90% of target, NaN until reached
    private double lastOutsideMs;       // last time outside VELOCITY_TOLERANCE
    private boolean insideNow;
    private int steadyCount;
    private double steadyMean, steadyM2, steadyMin, steadyMax; // Welford running stats
    private int lateSamples;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        Servo feeder = hardwareMap.get(Servo.class, "feeder");
        battery = hardwareMap.voltageSensor.iterator().next();

        launcher.setDirection(DcMotor.Direction.REVERSE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        feeder.setPosition(LauncherConfig.FEEDER_REST_POS);

        telemetry.addLine("No balls loaded. Gate stays closed.");
        telemetry.addData("Test", "runs until STOP, sample every %.0f ms", LauncherConfig.STABILITY_SAMPLE_MS);
        telemetry.addData("Load", "intake %b  transfer %b",
                LauncherConfig.STABILITY_INTAKE_ON, LauncherConfig.STABILITY_TRANSFER_ON);
        telemetry.update();

        waitForStart();
        if (!opModeIsActive()) return;

        runId = System.currentTimeMillis();
        RobotLog.ii(DATA_TAG, HEADER);

        try {
            runTest();
        } finally {
            stopMotors();
            RobotLog.ii(EVENT_TAG, "run_id=%d end: %s", runId, summary());
        }
    }

    private void runTest() {
        long startNs = System.nanoTime();
        long nextSampleNs = startNs;
        long prevNs = 0;
        double prevVelocity = Double.NaN;
        double prevWorkMs = Double.NaN;
        int sequence = 0;

        while (opModeIsActive()) {
            long nowNs = System.nanoTime();
            double elapsedMs = (nowNs - startNs) / 1e6;

            if (applyConfigIfChanged(nowNs)) {
                prevVelocity = Double.NaN; // acceleration across a config change means nothing
            }

            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }
            double target = sentTarget;
            double velocity = launcher.getVelocity();
            double error = target - velocity;
            double acceleration = Double.isNaN(prevVelocity)
                    ? Double.NaN : (velocity - prevVelocity) / ((nowNs - prevNs) / 1e9);
            double volts = battery.getVoltage();
            double launcherAmps = launcher.getCurrent(CurrentUnit.AMPS);
            double intakeAmps = intake.getCurrent(CurrentUnit.AMPS);
            double transferAmps = transfer.getCurrent(CurrentUnit.AMPS);

            updateMeasurements(nowNs, target, velocity);

            RobotLog.ii(DATA_TAG, String.format(Locale.US,
                    "%d,%d,%.1f,%.0f,%.1f,%.1f,%s,%.1f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%d,%d,%s",
                    runId, sequence, elapsedMs, target, velocity, error, blankIfNaN(acceleration, "%.1f"),
                    peak, volts, launcherAmps, intakeAmps, transferAmps,
                    sentP, sentI, sentD, sentF, sentIntakeOn ? 1 : 0, sentTransferOn ? 1 : 0,
                    blankIfNaN(prevWorkMs, "%.2f")));

            telemetry.addData("Flywheel velocity", velocity);
            telemetry.addData("Flywheel target", target);
            telemetry.addData("Flywheel error", error);
            telemetry.addData("Acceleration", Double.isNaN(acceleration) ? 0 : acceleration);
            telemetry.addData("Battery (V)", volts);
            telemetry.addData("Launcher current (A)", launcherAmps);
            telemetry.addData("Intake current (A)", intakeAmps);
            telemetry.addData("Transfer current (A)", transferAmps);
            telemetry.addData("Loop work (ms)", Double.isNaN(prevWorkMs) ? 0 : prevWorkMs);
            telemetry.addData("Elapsed (s)", elapsedMs / 1000);
            showSummary();
            telemetry.update();

            prevVelocity = velocity;
            prevNs = nowNs;
            prevWorkMs = (System.nanoTime() - nowNs) / 1e6;
            sequence++;

            // Wait for the next sample time. If we're already late, count it and start again from now.
            long intervalNs = (long) (LauncherConfig.STABILITY_SAMPLE_MS * 1e6);
            nextSampleNs += intervalNs;
            long waitNs = nextSampleNs - System.nanoTime();
            if (waitNs > 0) {
                sleep(waitNs / 1_000_000);
            } else {
                lateSamples++;
                nextSampleNs = System.nanoTime();
            }
        }
    }

    /** Sends PIDF, target and feed motor powers when any of them change. True if something was sent. */
    private boolean applyConfigIfChanged(long nowNs) {
        double intakePower = LauncherConfig.FEED_INTAKE_POWER;
        double transferPower = LauncherConfig.TRANSFER_POWER;
        boolean intakeOn = LauncherConfig.STABILITY_INTAKE_ON;
        boolean transferOn = LauncherConfig.STABILITY_TRANSFER_ON;
        if (LauncherConfig.KP == sentP && LauncherConfig.KI == sentI && LauncherConfig.KD == sentD
                && LauncherConfig.KF == sentF && LauncherConfig.TARGET_VELOCITY == sentTarget
                && intakeOn == sentIntakeOn && transferOn == sentTransferOn
                && intakePower == sentIntakePower && transferPower == sentTransferPower) {
            return false;
        }
        boolean firstTime = Double.isNaN(sentP);
        if (!firstTime) {
            RobotLog.ii(EVENT_TAG, "run_id=%d before change: %s", runId, summary());
        }

        sentP = LauncherConfig.KP;
        sentI = LauncherConfig.KI;
        sentD = LauncherConfig.KD;
        sentF = LauncherConfig.KF;
        sentTarget = LauncherConfig.TARGET_VELOCITY;
        sentIntakeOn = intakeOn;
        sentTransferOn = transferOn;
        sentIntakePower = intakePower;
        sentTransferPower = transferPower;

        launcher.setVelocityPIDFCoefficients(sentP, sentI, sentD, sentF);
        launcher.setVelocity(sentTarget);
        intake.setPower(intakeOn ? intakePower : 0);
        transfer.setPower(transferOn ? transferPower : 0);

        String config = String.format(Locale.US,
                "P %.4f I %.4f D %.4f F %.4f target %.0f intake %s transfer %s",
                sentP, sentI, sentD, sentF, sentTarget,
                intakeOn ? String.format(Locale.US, "%.2f", intakePower) : "off",
                transferOn ? String.format(Locale.US, "%.2f", transferPower) : "off");
        RobotLog.ii(EVENT_TAG, "run_id=%d %s: %s", runId, firstTime ? "start" : "config change", config);
        telemetry.log().add((firstTime ? "Start: " : "Changed: ") + config);

        resetMeasurements(nowNs);
        return true;
    }

    private void resetMeasurements(long nowNs) {
        segmentStartNs = nowNs;
        peak = 0;
        t10Ms = Double.NaN;
        t90Ms = Double.NaN;
        lastOutsideMs = 0;
        insideNow = false;
        steadyCount = 0;
        steadyMean = 0;
        steadyM2 = 0;
        steadyMin = Double.MAX_VALUE;
        steadyMax = -Double.MAX_VALUE;
    }

    private void updateMeasurements(long nowNs, double target, double velocity) {
        double ms = (nowNs - segmentStartNs) / 1e6;
        peak = Math.max(peak, velocity);
        if (Double.isNaN(t10Ms) && velocity >= 0.1 * target) t10Ms = ms;
        if (Double.isNaN(t90Ms) && velocity >= 0.9 * target) t90Ms = ms;

        insideNow = Math.abs(target - velocity) <= LauncherConfig.VELOCITY_TOLERANCE;
        if (!insideNow) lastOutsideMs = ms;

        if (ms >= LauncherConfig.STABILITY_STEADY_AFTER_SECONDS * 1000) {
            steadyCount++;
            double delta = velocity - steadyMean;
            steadyMean += delta / steadyCount;
            steadyM2 += delta * (velocity - steadyMean);
            steadyMin = Math.min(steadyMin, velocity);
            steadyMax = Math.max(steadyMax, velocity);
        }
    }

    private void showSummary() {
        telemetry.addData("Rise 10-90% (ms)", riseMs());
        telemetry.addData("Overshoot (ticks/s)", Math.max(0, peak - sentTarget));
        telemetry.addData("Settled at (ms)", insideNow ? lastOutsideMs : -1);
        telemetry.addData("Steady std dev (ticks/s)", steadyStdDev());
        telemetry.addData("Steady min / max", "%.0f / %.0f",
                steadyCount > 0 ? steadyMin : 0, steadyCount > 0 ? steadyMax : 0);
        telemetry.addData("Late samples", lateSamples);
    }

    private String summary() {
        return String.format(Locale.US,
                "rise_10_90_ms=%s peak=%.1f overshoot=%.1f settled_ms=%s steady_n=%d steady_mean=%s "
                        + "steady_std=%s steady_min=%s steady_max=%s late_samples=%d",
                blankIfNaN(riseMs(), "%.0f"), peak, Math.max(0, peak - sentTarget),
                insideNow ? String.format(Locale.US, "%.0f", lastOutsideMs) : "not_settled",
                steadyCount,
                steadyCount > 0 ? String.format(Locale.US, "%.1f", steadyMean) : "",
                blankIfNaN(steadyStdDev(), "%.2f"),
                steadyCount > 0 ? String.format(Locale.US, "%.1f", steadyMin) : "",
                steadyCount > 0 ? String.format(Locale.US, "%.1f", steadyMax) : "",
                lateSamples);
    }

    private double riseMs() {
        return t90Ms - t10Ms; // NaN until both are reached
    }

    private double steadyStdDev() {
        return steadyCount > 1 ? Math.sqrt(steadyM2 / (steadyCount - 1)) : Double.NaN;
    }

    private static String blankIfNaN(double value, String format) {
        return Double.isNaN(value) ? "" : String.format(Locale.US, format, value);
    }

    private void stopMotors() {
        launcher.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
    }
}
