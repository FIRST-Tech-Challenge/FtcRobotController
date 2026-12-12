package org.firstinspires.ftc.teamcode.Tests;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.methods.BatteryVoltage;
import org.firstinspires.ftc.teamcode.methods.FlywheelAutoTune;
import org.firstinspires.ftc.teamcode.methods.FlywheelPositionVelocity;
import org.firstinspires.ftc.teamcode.methods.Launcher;
import org.firstinspires.ftc.teamcode.methods.Transfer;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * One OpMode tunes both shooter motors, one after the other, with NO BALLS loaded.
 *
 *   1. Flywheel (fWheel): fresh KS/KV fit, P search, then KI search (same as Flywheel | Automatic Retune).
 *   2. Transfer (LaunchMech): fresh KS/KV fit and P search. No KI: Transfer has no integral term.
 *
 * Only one motor is powered at a time; intake stays off. Each motor writes its own raw CSV and
 * report to the flywheel-tuning folder, and a summary lists the values to copy. Nothing is
 * installed automatically.
 *
 * G1 LB hold: flywheel direction check.  G1 RB hold: transfer direction check.
 * G1 A: both (flywheel then transfer).  G1 X: flywheel only.  G1 Y: transfer only.  G1 B: abort.
 */
@TeleOp(name = "Shooter | Full Automatic Retune", group = "Diagnostics")
public final class ShooterAutoTuning extends OpMode {
    private static final double STOPPED_TICKS_S = 30;
    /** Direction-check power (team set 0.6). */
    private static final double CHECK_POWER = .6;

    /** One tuned motor: hardware, its tuner and its files. */
    private final class Channel {
        final String name;
        final DcMotorEx motor;
        final double motorSign, codeEncoderSign;
        final boolean pidOnly;
        final FlywheelAutoTune tune = new FlywheelAutoTune();
        final FlywheelPositionVelocity estimate60 = new FlywheelPositionVelocity(.060);
        final FlywheelPositionVelocity estimate100 = new FlywheelPositionVelocity(.100);
        double encoderSign = 1, candidateSign, signSince = Double.NaN, checkStarted;
        boolean calibrated, checkAllowed, wasChecking, saved = true;
        BufferedWriter log;
        File report;
        String logLocation = "not run", runOf = "";
        // This loop's reads
        int position;
        double raw, positionTime, positionReadMs, velocityTime, velocityReadMs, pos60, pos100;

        Channel(String name, DcMotorEx motor, FlywheelAutoTune.Profile profile, double motorSign,
                double codeEncoderSign, boolean pidOnly) {
            this.name = name; this.motor = motor; this.motorSign = motorSign;
            this.codeEncoderSign = codeEncoderSign; this.pidOnly = pidOnly;
            tune.setProfile(profile);
        }

        /**
         * Bulk caching is MANUAL: the first encoder read on each hub fetches all its encoders in
         * one command; later reads on that hub come from the cache. Each motor keeps its own read
         * timestamp, so this is correct whether the two motors share a hub or not.
         */
        void read() {
            double start = System.nanoTime() / 1e9;
            position = motor.getCurrentPosition();
            double end = System.nanoTime() / 1e9;
            positionTime = (start + end) / 2;
            positionReadMs = (end - start) * 1000;
            start = System.nanoTime() / 1e9;
            raw = motor.getVelocity();
            end = System.nanoTime() / 1e9;
            velocityTime = (start + end) / 2; velocityReadMs = (end - start) * 1000;
            pos60 = estimate60.update(positionTime, position);
            pos100 = estimate100.update(positionTime, position);
        }

        boolean stopped() { return Double.isFinite(raw) && Math.abs(raw) < STOPPED_TICKS_S; }

        private double lastPower = Double.NaN;

        /** Skip repeated identical writes: each setPower is its own hub command. */
        void apply(double power) {
            if (power != lastPower) { motor.setPower(power); lastPower = power; }
        }

        /** Returns the power to apply while the direction button is held. */
        double check(boolean held, double now) {
            double output = 0;
            if (held) {
                if (!wasChecking) {
                    calibrated = false;
                    checkAllowed = stopped();
                    checkStarted = now;
                    candidateSign = 0;
                    signSince = Double.NaN;
                }
                if (checkAllowed && now - checkStarted <= 3) {
                    output = CHECK_POWER;
                    if (Math.abs(raw) >= STOPPED_TICKS_S) {
                        double sign = Math.signum(raw);
                        if (candidateSign != sign || Double.isNaN(signSince)) { candidateSign = sign; signSince = now; }
                        if (now - signSince >= .5) { encoderSign = sign; calibrated = true; }
                    } else { calibrated = false; signSince = Double.NaN; }
                }
            }
            wasChecking = held;
            return output;
        }

        boolean begin(double now, String runId) {
            if (!openLog(runId)) return false;
            estimate60.reset(); estimate100.reset();
            estimate60.update(positionTime, position); estimate100.update(positionTime, position);
            if (pidOnly) tune.startPosition(now); else tune.startCombinedPosition(now);
            saved = false;
            runOf = runId;
            return true;
        }

        /** Advances the tuner one loop and returns its motor power. */
        double step(double now, double battery, double dt, double runStarted) {
            try {
                log.write(String.format(Locale.US,
                        "%.6f,%s,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.7f,%.7f,%.9f",
                        now - runStarted, tune.stage(), dt * 1000, tune.target(), encoderSign * raw,
                        battery, tune.requestedVolts(), tune.power(), tune.power() * battery,
                        tune.kP(), tune.kS(), tune.kV()));
                log.write(String.format(Locale.US, ",%d,%.6f,%.3f,%.6f,%.3f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.7f,%.5f,%s,%.4f,%.4f,%.3f,%b\n",
                        position, positionTime - runStarted, positionReadMs, velocityTime - runStarted, velocityReadMs,
                        encoderSign * pos60, encoderSign * pos100,
                        estimate60.spanSeconds() * 1000, estimate100.spanSeconds() * 1000,
                        estimate60.centerAgeSeconds() * 1000, estimate100.centerAgeSeconds() * 1000,
                        tune.kI(), tune.integralVolts(), tune.comparison(), tune.measuredVelocity(),
                        tune.controlVelocity(), tune.feedbackAgeSeconds() * 1000, tune.fastRecovery()));
                tune.updatePosition(now, positionTime, position, raw, encoderSign, battery,
                        encoderSign * pos60, encoderSign * pos100);
                return tune.power();
            } catch (IOException ex) {
                tune.abort("Raw log write failed: " + ex.getMessage());
                return 0;
            }
        }

        void flush() {
            if (log == null) return;
            try { log.flush(); } catch (IOException ex) { tune.abort("Raw log flush failed: " + ex.getMessage()); }
        }

        private boolean openLog(String runId) {
            try {
                File directory = storageDirectory();
                String base = name + "-" + runId;
                File csv = new File(directory, base + ".csv");
                report = new File(directory, base + "-report.txt");
                log = new BufferedWriter(new FileWriter(csv));
                log.write("time_s,stage,loop_ms,target_ticks_s,raw_ticks_s,battery_V,previous_requested_V,previous_power,estimated_applied_V,kP,kS,kV,encoder_position_ticks,position_time_s,position_read_ms,velocity_time_s,velocity_read_ms,pos60_ticks_s,pos100_ticks_s,pos60_span_ms,pos100_span_ms,pos60_center_age_ms,pos100_center_age_ms,kI,previous_integral_V,comparison,previous_position200_ticks_s,previous_control_ticks_s,previous_position200_center_age_ms,previous_fast_recovery\n");
                logLocation = csv.getAbsolutePath();
                return true;
            } catch (IOException ex) {
                tune.abort("Cannot start without raw log: " + ex.getMessage());
                if (log != null) { try { log.close(); } catch (IOException ignored) { } log = null; }
                return false;
            }
        }

        void save() {
            if (saved) return;
            saved = true;
            try {
                if (log != null) log.close();
                try (BufferedWriter out = new BufferedWriter(new FileWriter(report))) {
                    out.write(String.format(Locale.US, "Motor %s: MOTOR0_POWER_SIGN=%.0f ENCODER_SIGN_0=%.0f (code has %.0f)%n",
                            name, motorSign, encoderSign, codeEncoderSign));
                    out.write("Encoder position is unsigned-by-calibration SDK count; velocity/slopes are multiplied by ENCODER_SIGN_0.\n");
                    out.write("Read midpoint timestamps are host approximations, not hardware sample timestamps.\n");
                    if (pidOnly) out.write("P-only run: production Transfer has no integral term, so no KI search.\n");
                    out.write(tune.report());
                    out.write("No production gains changed. Recheck with balls and another battery state.\n");
                }
            } catch (IOException ex) {
                status += " | " + name + " report save failed: " + ex.getMessage();
            } finally { log = null; }
        }
    }

    private List<LynxModule> hubs;
    private BatteryVoltage batteryVoltage;
    private DcMotorEx intake;
    private Channel flywheel, transfer;
    private final List<Channel> queue = new ArrayList<>();
    private Channel current;
    private boolean previousA, previousB, previousX, previousY, sequenceSaved = true;
    private double runStarted, lastFlush, lastTelemetry, previousLoop;
    private String runId = "", status = "Clear ALL balls. Hold G1 LB (flywheel) and G1 RB (transfer) to check direction.";
    private String summaryLocation = "no run yet";

    @Override public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        // One hub command per loop for every encoder. Two motors read separately were too slow
        // for the 60 ms position estimate (it needs 4 samples per window, so loops under ~15 ms).
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        batteryVoltage = new BatteryVoltage(hardwareMap);   // rate-limited to 10 Hz
        DcMotorEx wheel = hardwareMap.get(DcMotorEx.class, "fWheel");
        DcMotorEx mech = hardwareMap.get(DcMotorEx.class, "LaunchMech");
        intake = hardwareMap.get(DcMotorEx.class, "Intake");
        for (DcMotorEx m : new DcMotorEx[]{wheel, mech, intake}) m.setPower(0);
        wheel.setDirection(DcMotorSimple.Direction.FORWARD);
        wheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        wheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // Same configuration as production Transfer.
        mech.setDirection(DcMotorSimple.Direction.FORWARD);
        mech.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        mech.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flywheel = new Channel("flywheel", wheel, FlywheelAutoTune.FLYWHEEL,
                Launcher.MOTOR0_POWER_SIGN, Launcher.ENCODER_SIGN_0, false);
        transfer = new Channel("transfer", mech, FlywheelAutoTune.TRANSFER,
                Transfer.MOTOR0_POWER_SIGN, Transfer.ENCODER_SIGN_0, true);
        telemetry.addLine(status);
        telemetry.addLine("A: both (about 18 min) | X: flywheel only | Y: transfer only | B: abort");
        telemetry.update();
    }

    @Override public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        flywheel.read();
        transfer.read();
        double battery = batteryVoltage.get();
        double now = System.nanoTime() / 1e9;
        double dt = previousLoop == 0 ? 0 : now - previousLoop;
        previousLoop = now;
        boolean a = gamepad1.a && !previousA, b = gamepad1.b && !previousB;
        boolean x = gamepad1.x && !previousX, y = gamepad1.y && !previousY;
        previousA = gamepad1.a; previousB = gamepad1.b; previousX = gamepad1.x; previousY = gamepad1.y;
        boolean running = current != null && current.tune.active();
        boolean batteryOk = Double.isFinite(battery) && battery > 0;
        double flyPower = 0, transferPower = 0;

        if (b || (running && !batteryOk)) {
            abortAll(b ? "Aborted by G1 B" : "Invalid battery reading");
        } else if (running) {
            double power = current.step(now, battery, dt, runStarted);
            if (current == flywheel) flyPower = power; else transferPower = power;
            if (now - lastFlush >= 1) { current.flush(); lastFlush = now; }
            status = current.name + ": " + current.tune.message();
        } else if (gamepad1.left_bumper || gamepad1.right_bumper) {
            flyPower = flywheel.check(gamepad1.left_bumper, now);
            transferPower = transfer.check(gamepad1.right_bumper && !gamepad1.left_bumper, now);
            status = checkStatus();
        } else {
            flywheel.check(false, now);
            transfer.check(false, now);
            if (a || x || y) startSequence(a || x, a || y, now);
        }

        // Advance the sequence when a motor finishes.
        if (current != null && !current.tune.active()) {
            current.save();
            boolean ok = current.tune.stage() == FlywheelAutoTune.Stage.COMPLETE;
            Channel next = queue.isEmpty() ? null : queue.remove(0);
            if (ok && next != null) {
                if (!next.begin(now, runId)) {
                    status = next.name + ": " + next.tune.message();
                    queue.clear(); current = null; saveSummary();
                }
                else { current = next; status = next.name + " started; flywheel coasts down."; }
            } else {
                if (!ok) status = current.name + " stopped: " + current.tune.message()
                        + (next != null ? " | " + next.name + " skipped." : "");
                queue.clear();
                current = null;
                saveSummary();
            }
        }

        flywheel.apply(flyPower == 0 ? 0 : flywheel.motorSign * flyPower);
        transfer.apply(transferPower == 0 ? 0 : transfer.motorSign * transferPower);
        showTelemetry(now, battery, dt, flyPower, transferPower);
    }

    private void startSequence(boolean doFlywheel, boolean doTransfer, double now) {
        List<Channel> wanted = new ArrayList<>();
        if (doFlywheel) wanted.add(flywheel);
        if (doTransfer) wanted.add(transfer);
        for (Channel c : wanted) {
            if (!c.calibrated) { status = "Do the " + c.name + " direction check first (" + (c == flywheel ? "LB" : "RB") + ")."; return; }
        }
        if (!flywheel.stopped() || !transfer.stopped()) { status = "Let both motors stop before starting."; return; }
        runId = Long.toString(System.currentTimeMillis());
        queue.clear();
        queue.addAll(wanted);
        Channel first = queue.remove(0);
        if (!first.begin(now, runId)) { status = first.name + ": " + first.tune.message(); queue.clear(); return; }
        current = first;
        runStarted = lastFlush = now;
        sequenceSaved = false;
        status = first.name + " started. Feed stays off. B aborts.";
    }

    private void abortAll(String reason) {
        for (Channel c : new Channel[]{flywheel, transfer}) {
            if (c.tune.active()) c.tune.abort(reason);
            c.save();
        }
        queue.clear();
        current = null;
        status = reason;
        saveSummary();
    }

    private String checkStatus() {
        StringBuilder sb = new StringBuilder();
        for (Channel c : new Channel[]{flywheel, transfer}) {
            sb.append(c.name).append(c.calibrated ? String.format(Locale.US, " learned sign %.0f", c.encoderSign)
                    : c.checkAllowed ? String.format(Locale.US, " checking (%.0f%% power, 3 s max)", CHECK_POWER * 100)
                    : " not checked").append(". ");
        }
        return sb.append("Release, let motors stop, then A/X/Y.").toString();
    }

    private void saveSummary() {
        if (sequenceSaved) return;
        sequenceSaved = true;
        try {
            File file = new File(storageDirectory(), "shooter-tune-" + runId + "-summary.txt");
            try (BufferedWriter out = new BufferedWriter(new FileWriter(file))) {
                out.write("Shooter automatic retune " + runId + ". Nothing was installed. Review each report first.\n\n");
                for (Channel c : new Channel[]{flywheel, transfer}) {
                    FlywheelAutoTune t = c.tune;
                    if (!c.runOf.equals(runId)) continue;   // only motors from this run
                    out.write(String.format(Locale.US, "%s: stage %s, validation %s%n  %s%n", c.name, t.stage(),
                            t.passed() ? "PASSED" : "NOT passed", t.message()));
                    if (t.stage() == FlywheelAutoTune.Stage.COMPLETE) {
                        String file2 = c == flywheel ? "Launcher.java" : "Transfer.java";
                        out.write(String.format(Locale.US, "  Copy into %s:%n    KS = %.7f, KV = %.9f;%n    KP = %.4f;%n",
                                file2, t.kS(), t.kV(), t.kP()));
                        if (!c.pidOnly) out.write(String.format(Locale.US, "    KI = %.4f;%n", t.kI()));
                        if (c.encoderSign != c.codeEncoderSign)
                            out.write(String.format(Locale.US, "    ENCODER_SIGN_0 = %.1f;  (code has %.1f)%n",
                                    c.encoderSign, c.codeEncoderSign));
                    }
                    out.write("  Raw log: " + c.logLocation + "\n\n");
                }
            }
            summaryLocation = file.getAbsolutePath();
        } catch (IOException ex) {
            status += " | Summary save failed: " + ex.getMessage();
        }
    }

    private void showTelemetry(double now, double battery, double dt, double flyPower, double transferPower) {
        if (now - lastTelemetry < .1) return;
        lastTelemetry = now;
        telemetry.addData("Status", status);
        telemetry.addData("Battery / loop ms", "%.2f / %.1f", battery, dt * 1000);
        for (Channel c : new Channel[]{flywheel, transfer}) {
            FlywheelAutoTune t = c.tune;
            telemetry.addData(c.name, "%s %s | target %.0f | pos200 %.1f | raw %.0f | power %.3f",
                    t.stage(), t.comparison(), t.target(), t.measuredVelocity(), c.encoderSign * c.raw,
                    c == flywheel ? flyPower : transferPower);
            telemetry.addData(c.name + " KS / KV / KP / KI", "%.5f / %.8f / %.4f / %.4f", t.kS(), t.kV(), t.kP(), t.kI());
            telemetry.addData(c.name + " sign learned / code", "%s %.0f / %.0f",
                    c.calibrated ? "yes" : "no", c.encoderSign, c.codeEncoderSign);
            if (!t.trials().isEmpty()) {
                FlywheelAutoTune.Trial last = t.trials().get(t.trials().size() - 1);
                telemetry.addData(c.name + " last window", "%s RMS %.2f peak %.2f within10 %.0f%%",
                        last.stage, last.rmsError, last.peakError, last.withinFraction * 100);
            }
        }
        telemetry.addData("Summary", summaryLocation);
        telemetry.addLine("NO BALLS. LB/RB direction checks | A both | X flywheel | Y transfer | B abort");
        telemetry.update();
    }

    private File storageDirectory() throws IOException {
        File base = hardwareMap.appContext.getExternalFilesDir(null);
        if (base == null) throw new IOException("External app storage unavailable");
        File directory = new File(base, "flywheel-tuning");
        if (!directory.isDirectory() && !directory.mkdirs()) throw new IOException("Cannot create log directory");
        return directory;
    }

    @Override public void stop() {
        if (flywheel != null) flywheel.motor.setPower(0);
        if (transfer != null) transfer.motor.setPower(0);
        if (intake != null) intake.setPower(0);
        if (flywheel != null) abortAll("Stopped by OpMode STOP");
    }
}
