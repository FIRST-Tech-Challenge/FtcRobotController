package org.firstinspires.ftc.teamcode.methods;

/**
 * Stored-batch feeding.
 *
 * CONTINUOUS (original behavior): both feed motors run nonstop once the flywheel is ready,
 * so balls 2-4 meet a flywheel that has not recovered from the previous ball.
 *
 * PACED: each ball contact is detected from the flywheel speed dip. Transfer and intake
 * stop immediately, the flywheel is allowed to recover, then the transfer ramps again and
 * advances the next ball. Every ball therefore starts from (nearly) the same wheel speed.
 *
 * Shots are detected and counted in both modes so they can be logged and compared.
 * The encoder dip is an estimate of ball contact, not proof that a ball scored.
 */
public final class SynchronizedFeed {
    public enum State { IDLE, WAIT_FLYWHEEL, RAMP_TRANSFER, FEED, RECOVER, FAULT }
    public enum Mode { CONTINUOUS, PACED }

    /**
     * Shooting transfer speed, ticks/s. One place to change. History: "1440" really ran about 1800
     * before the transfer encoder fix; a true 1440 landed shorter; 1720 hit best (29/48) but the
     * transfer was at full power 43-46% of the time below 11.2 V (volley test 1796435217611),
     * averaging about 1630. 1600 kept headroom on a tired battery. At 1500 (run 1796437655240)
     * balls meeting the flywheel with the transfer under 1450 hit 10/15, over 1550 only 2/18,
     * so 1000 tests whether a slow arrival is the fix. 1000 hit 23/48 (run 1796439014987). After
     * removing noodles and retuning: 700 9/16, 1000 4/16, 1300 10/16 (run 1796678517451); 1300 to confirm.
     * Flywheel 1517 sweep (run 1797020683606): 1100 15/16, 1300 13/16, 1500 16/16; no clear transfer effect, kept 1300.
     */
    public static final double TRANSFER_TARGET = 1300, RAMP_SECONDS = .100;
    public static final double FLYWHEEL_TOLERANCE = 50, FLYWHEEL_DWELL = .100;

    // Shot detection on raw SDK velocity, which moves in 20 ticks/s steps. Volley test
    // 1796416652599 (target 1497): detected balls dropped 77, missed balls 57 (one step short
    // of 60), steady noise reached 37. 45 catches the 57s and ignores the 37s.
    /** A drop this far below min(recent peak, target) counts as a ball contact. */
    public static final double SHOT_DROP = 45;
    /** After a contact, the wheel must rise this far above the dip minimum to re-arm. */
    public static final double SHOT_REARM_RISE = 40;
    /**
     * PACED: while recovering with the transfer stopped (|speed| below this), no new ball can be
     * pushed in, so a second dip is the same ball and is not counted. Volley test 1796430207239:
     * every double count happened with the transfer at -60..0 ticks/s; every real contact had it
     * above 1000. A time lockout would not work: a real pair arrived 0.15 s apart.
     */
    public static final double TRANSFER_STOPPED_TICKS = 150;
    /**
     * PACED backup counter on the smooth 200 ms position velocity (about +/-2 noise, no 20-tick
     * steps). The raw detector misses balls whose raw dip lands one 20-tick step short (37 at target
     * 1497). Replayed on four volley tests (1796431268107 .. 1796433946403), every ball showed a
     * smooth dip of 25-61 ticks/s; counts were identical for limits 12-20. Volley test 1796435217611:
     * softest real dip 15, largest pre-ball noise 8.8, so 12 was chosen.
     * Raised to 30 (Dec 11, tight chain, KP .048): with 12, the transfer pressing a ball against the
     * wheel sagged the smooth speed 13-20 ticks/s, this counter fired, RECOVER stopped the transfer, the
     * ball stalled and was counted again on the next feed (Field Calibration loop logs
     * 1797037441719/585533/631521; also volley test 1797020683606 volley 9). Replayed on those plus volley
     * tests 1796853340308 and 1797020683606: every real ball dipped 56-121, every false sag 13-20.
     */
    public static final double SMOOTH_SHOT_DROP = 30, SMOOTH_REARM_RISE = 10;
    /** A raw and a smooth detection this close together are the same ball (smooth lags ~0.1 s). */
    public static final double SOURCE_MERGE_SECONDS = .25;

    // Paced-mode defaults; a test can change them per instance while idle.
    public static final double PACED_RECOVER_TOLERANCE = 25;
    public static final double PACED_RECOVER_DWELL = .050;

    private State state = State.IDLE;
    private double phaseStart, lastTime = Double.NaN, fStable = Double.NaN;
    private double transferTarget, feedSeconds;
    private boolean intakeEnabled;
    private String fault = "";
    private double rampSeconds = RAMP_SECONDS;

    private Mode mode = Mode.CONTINUOUS;
    private double transferSetpoint = TRANSFER_TARGET;
    private double pacedTolerance = PACED_RECOVER_TOLERANCE;
    private double pacedDwell = PACED_RECOVER_DWELL;
    private double pacedStable = Double.NaN;

    // Shot detector
    private boolean inDip;
    private double peakSinceArm = Double.NaN, dipMin = Double.NaN;
    private boolean smoothInDip;
    private double smoothPeak = Double.NaN, smoothDipMin = Double.NaN;
    private double lastRawShotTime = Double.NaN, lastSmoothShotTime = Double.NaN;
    private int shotCount;
    private boolean shotThisUpdate;
    private double lastShotTime = Double.NaN, lastRecoverSeconds = Double.NaN;

    /** Per-instance experiment setting; never change a batch already in progress. */
    public void setRampSeconds(double seconds) {
        if (!Double.isFinite(seconds) || seconds <= 0) throw new IllegalArgumentException("Positive finite ramp required");
        requireIdle();
        rampSeconds = seconds;
    }

    public void setMode(Mode newMode) {
        if (newMode == null) throw new IllegalArgumentException("Mode required");
        requireIdle();
        mode = newMode;
    }

    /** Transfer speed while feeding, ticks/s. Lower values space balls further apart. */
    public void setTransferSetpoint(double ticksPerSecond) {
        if (!Double.isFinite(ticksPerSecond) || ticksPerSecond <= 0)
            throw new IllegalArgumentException("Positive finite transfer setpoint required");
        requireIdle();
        transferSetpoint = ticksPerSecond;
    }

    /** Recovery waits for this tolerance and dwell with no deadline. */
    public void setPacedRecovery(double tolerance, double dwellSeconds) {
        if (!(tolerance > 0) || !(dwellSeconds >= 0)
                || !Double.isFinite(tolerance) || !Double.isFinite(dwellSeconds))
            throw new IllegalArgumentException("Finite tolerance > 0 and dwell >= 0 required");
        requireIdle();
        pacedTolerance = tolerance;
        pacedDwell = dwellSeconds;
    }

    private void requireIdle() {
        if (state != State.IDLE) throw new IllegalStateException("Change feed settings only while idle");
    }

    public State state() { return state; }
    public Mode mode() { return mode; }
    public double transferSetpoint() { return transferSetpoint; }
    public double transferTarget() { return transferTarget; }
    public boolean intakeEnabled() { return intakeEnabled; }
    public double feedSeconds() { return feedSeconds; }
    public String fault() { return fault; }
    /** Ball contacts detected since the current request began. */
    public int shotCount() { return shotCount; }
    /** True only on the update() that detected a new contact. */
    public boolean shotDetected() { return shotThisUpdate; }
    public double lastShotTime() { return lastShotTime; }
    /** Diagnostics only: last raw (fast) and smooth detector crossings, counted or merged. */
    public double lastRawShotTime() { return lastRawShotTime; }
    public double lastSmoothShotTime() { return lastSmoothShotTime; }
    public boolean rawInDip() { return inDip; }
    public boolean smoothInDip() { return smoothInDip; }
    /** PACED only: seconds the most recent RECOVER phase lasted. */
    public double lastRecoverSeconds() { return lastRecoverSeconds; }
    /** Retained for existing CSV schemas; recovery has no timeout. */
    public int recoverTimeouts() { return 0; }

    public void cancel() {
        transferTarget = 0; intakeEnabled = false;
        fStable = Double.NaN; pacedStable = Double.NaN; lastTime = Double.NaN;
        shotThisUpdate = false;
        if (state != State.FAULT) state = State.IDLE;
    }
    public void abort(String reason) { fault = reason; state = State.FAULT; cancel(); }
    public void clearFault() { fault = ""; state = State.IDLE; cancel(); }

    public void update(double now, boolean request, boolean wheelEnabled,
                       double target, double flywheel, double transfer) {
        update(now, request, wheelEnabled, target, flywheel, transfer, true);
    }

    /** TeleOp can request feeding independently of flywheel enable/readiness. */
    public void update(double now, boolean request, boolean wheelEnabled,
                       double target, double flywheel, double transfer, boolean waitForFlywheel) {
        updateSignals(now, request, wheelEnabled, target, flywheel, transfer, waitForFlywheel, flywheel, false, Double.NaN);
    }

    /** Smooth velocity gates readiness; fast velocity detects contact and vetoes premature recovery. */
    public void update(double now, boolean request, boolean wheelEnabled,
                       double target, double flywheel, double transfer, boolean waitForFlywheel,
                       double fastFlywheel, double positionWindowStart) {
        updateSignals(now, request, wheelEnabled, target, flywheel, transfer, waitForFlywheel, fastFlywheel, true, positionWindowStart);
    }

    private void updateSignals(double now, boolean request, boolean wheelEnabled,
                       double target, double flywheel, double transfer, boolean waitForFlywheel,
                       double fastFlywheel, boolean positionFeedback, double positionWindowStart) {
        boolean wasFeeding = intakeEnabled;
        transferTarget = 0; intakeEnabled = false; shotThisUpdate = false;
        if (state == State.FAULT) return;
        if (!Double.isFinite(now)) now = Double.isFinite(lastTime) ? lastTime + .02 : 0;
        if (Double.isFinite(lastTime) && now <= lastTime) now = lastTime + .02;
        double dt = now - lastTime;
        if (wasFeeding && Double.isFinite(dt) && dt > 0) feedSeconds += dt;
        lastTime = now;
        if (!request || (waitForFlywheel && (!wheelEnabled || target == 0))) { cancel(); return; }
        if (state == State.IDLE) {
            lastTime = now;
            resetShotDetector();
            transition(waitForFlywheel ? State.WAIT_FLYWHEEL : State.RAMP_TRANSFER, now);
        }
        if (waitForFlywheel && (!Double.isFinite(flywheel) || !Double.isFinite(fastFlywheel)
                || (positionFeedback && (!Double.isFinite(positionWindowStart) || positionWindowStart > now)))) {
            fStable = pacedStable = Double.NaN;
            if (state != State.RECOVER) transition(State.WAIT_FLYWHEEL, now);
            return;
        }
        boolean fReady = Math.abs(target - flywheel) <= FLYWHEEL_TOLERANCE
                && Math.abs(target - fastFlywheel) <= FLYWHEEL_TOLERANCE;
        fStable = since(fReady, fStable, now);
        if (state == State.RAMP_TRANSFER || state == State.FEED || state == State.RECOVER) {
            boolean transferStopped = mode == Mode.PACED && state == State.RECOVER
                    && Double.isFinite(transfer) && Math.abs(transfer) < TRANSFER_STOPPED_TICKS;
            shotThisUpdate = Double.isFinite(fastFlywheel) && detectShot(now, target, fastFlywheel, transferStopped);
            // PACED only, and only when 'flywheel' is the smooth position velocity.
            if (!shotThisUpdate && mode == Mode.PACED && positionFeedback && Double.isFinite(flywheel))
                shotThisUpdate = detectSmoothShot(now, target, flywheel, transferStopped);
        }
        if (waitForFlywheel && mode == Mode.PACED && shotThisUpdate
                && (state == State.RAMP_TRANSFER || state == State.FEED || state == State.RECOVER)) {
            // Stop pushing the next ball while the wheel recovers from this one.
            // A second detected contact during recovery restarts freshness and dwell for the newest ball.
            transition(State.RECOVER, now);
            pacedStable = Double.NaN;
        }
        double elapsed = now - phaseStart;
        switch (state) {
            case WAIT_FLYWHEEL:
                if (held(fStable, now, FLYWHEEL_DWELL)) {
                    transition(State.RAMP_TRANSFER, now);
                }
                break;
            case RAMP_TRANSFER:
                transferTarget = transferSetpoint * Math.min(1, elapsed / rampSeconds);
                intakeEnabled = transferTarget > 0;
                if (elapsed >= rampSeconds) transition(State.FEED, now);
                break;
            case FEED:
                // CONTINUOUS empties the whole tunnel through shot dips.
                // PACED leaves FEED above as soon as a contact is detected.
                transferTarget = transferSetpoint; intakeEnabled = true;
                break;
            case RECOVER:
                if (mode == Mode.PACED) {
                    boolean settled = Math.abs(target - flywheel) <= pacedTolerance
                            && Math.abs(target - fastFlywheel) <= pacedTolerance
                            && (!positionFeedback || (elapsed >= FlywheelFeedback.WINDOW_SECONDS
                                    && positionWindowStart >= phaseStart));
                    pacedStable = since(settled, pacedStable, now);
                    if (held(pacedStable, now, pacedDwell)) {
                        lastRecoverSeconds = elapsed;
                        transition(State.RAMP_TRANSFER, now);
                        // The ramp starts from zero on the next update.
                        transferTarget = 0; intakeEnabled = false;
                    }
                } else if (held(fStable, now, FLYWHEEL_DWELL)) {
                    transition(State.RAMP_TRANSFER, now);
                }
                break;
            default: break;
        }
        if (state == State.FAULT) { transferTarget = 0; intakeEnabled = false; }
    }

    private void resetShotDetector() {
        inDip = false; peakSinceArm = Double.NaN; dipMin = Double.NaN;
        smoothInDip = false; smoothPeak = Double.NaN; smoothDipMin = Double.NaN;
        lastRawShotTime = Double.NaN; lastSmoothShotTime = Double.NaN;
        shotCount = 0;
        lastShotTime = Double.NaN; lastRecoverSeconds = Double.NaN;
    }

    private boolean detectShot(double now, double target, double flywheel, boolean transferStopped) {
        if (!Double.isFinite(flywheel) || !Double.isFinite(target) || target <= 0) return false;
        if (!inDip) {
            if (Double.isNaN(peakSinceArm) || flywheel > peakSinceArm) peakSinceArm = flywheel;
            // Reference never exceeds target, so a noisy high sample cannot fake a dip.
            double reference = Math.min(peakSinceArm, target);
            if (reference - flywheel >= SHOT_DROP) {
                inDip = true; dipMin = flywheel;
                // Same ball (transfer stopped): track the dip so the detector re-arms, but do not count.
                if (transferStopped) return false;
                lastRawShotTime = now;
                // Smooth counter already counted this ball just before the raw dip crossed.
                if (within(now, lastSmoothShotTime, SOURCE_MERGE_SECONDS)) return false;
                shotCount++; lastShotTime = now;
                return true;
            }
        } else {
            dipMin = Math.min(dipMin, flywheel);
            if (flywheel - dipMin >= SHOT_REARM_RISE) {
                inDip = false; peakSinceArm = flywheel;
            }
        }
        return false;
    }

    /** Backup counter on smooth velocity; merges with raw detections of the same ball. */
    private boolean detectSmoothShot(double now, double target, double smooth, boolean transferStopped) {
        if (!Double.isFinite(target) || target <= 0) return false;
        if (!smoothInDip) {
            if (Double.isNaN(smoothPeak) || smooth > smoothPeak) smoothPeak = smooth;
            if (Math.min(smoothPeak, target) - smooth >= SMOOTH_SHOT_DROP) {
                smoothInDip = true; smoothDipMin = smooth;
                // In RECOVER the transfer is commanded off; the raw detector handles any momentum-carried
                // ball, and a late smooth dip there is the ball already counted.
                if (transferStopped || state == State.RECOVER
                        || within(now, lastRawShotTime, SOURCE_MERGE_SECONDS)) return false;
                shotCount++; lastShotTime = now; lastSmoothShotTime = now;
                return true;
            }
        } else {
            smoothDipMin = Math.min(smoothDipMin, smooth);
            if (smooth - smoothDipMin >= SMOOTH_REARM_RISE) { smoothInDip = false; smoothPeak = smooth; }
        }
        return false;
    }

    private static boolean within(double now, double then, double seconds) {
        return Double.isFinite(then) && now - then >= 0 && now - then <= seconds;
    }

    private void transition(State next, double now) { state = next; phaseStart = now; }
    private static double since(boolean value, double since, double now) {
        return value ? Double.isNaN(since) ? now : since : Double.NaN;
    }
    private static boolean held(double since, double now, double duration) {
        return Double.isFinite(since) && now - since >= duration;
    }
}
