package org.firstinspires.ftc.teamcode.methods;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * One-button pose shooting sequence. SDK-free: the OpMode feeds it pose, turret, volley and button state each
 * loop and applies its outputs (hold pose, turret target, flywheel target, fire edge, cancel).
 *
 * IDLE -> SETTLING: press. The robot holds the pose where the button was pressed. The turret pre-aims and the
 *   flywheel pre-spins from the live pose; nothing fires.
 * SETTLING -> AIMING: the pose stayed within SETTLE_POS_IN / SETTLE_HEADING_DEG of the hold pose, and moved
 *   slower than SETTLE_SPEED_IN_S / SETTLE_TURN_DEG_S, for SETTLE_WINDOW_S. The mean pose of that window is
 *   locked and the model is evaluated once; turret angle and flywheel speed are then fixed.
 * AIMING -> FIRING: turret within AIM_TOL_DEG of the locked target and turning slower than AIM_RATE_DEG_S for
 *   AIM_DWELL_S. One fire edge starts the existing paced volley (which still waits for the flywheel itself).
 * FIRING -> IDLE: the volley ends (complete, timeout, fault) or any readiness check fails, which cancels the
 *   feed immediately.
 *
 * Every readiness condition is re-checked on every loop of every state, not just at the press: pose validity,
 * drift from the hold/locked pose, turret error, turret and field reference validity, and the model. Any
 * cancel input or a second press cancels. Each state has a timeout, and the whole sequence has one.
 */
public final class PoseShootingControl {
    public enum State { IDLE, SETTLING, AIMING, FIRING }

    public static final double SETTLE_POS_IN = 1.0, SETTLE_HEADING_DEG = 2.0;
    public static final double SETTLE_SPEED_IN_S = 1.0, SETTLE_TURN_DEG_S = 2.0, SETTLE_WINDOW_S = .15;
    public static final double AIM_TOL_DEG = 1.5, AIM_RATE_DEG_S = 5, AIM_DWELL_S = .10;
    /** During SETTLING a push beyond this cancels (the hold could not keep the robot near the press pose). */
    public static final double PUSH_ABORT_IN = 4.0, PUSH_ABORT_DEG = 6.0;
    /** After the lock (AIMING, FIRING): drift from the locked pose that cancels. */
    public static final double DRIFT_ABORT_IN = 1.5, DRIFT_ABORT_DEG = 2.0;
    /** During FIRING: turret error above AIM_TOL_DEG for this long cancels the feed. */
    public static final double TURRET_ERROR_ABORT_S = .15;
    public static final double SETTLE_TIMEOUT_S = 2.0, AIM_TIMEOUT_S = 2.0, SEQUENCE_TIMEOUT_S = 18.0;
    /** The volley must report active within this time of the fire edge. */
    public static final double VOLLEY_START_TIMEOUT_S = .5;

    /** Per-loop inputs. Angles in degrees, positions in inches, field frame. */
    public static final class Inputs {
        public double now, x, y, heading;
        public boolean poseValid = true;
        /** G1 Y rising edge. */
        public boolean press;
        /** Name of an active cancel input (sticks, B, BACK, RB, D-pad, LB), or null. */
        public String cancelInput;
        public boolean referenceConfirmed = true, turretValid = true;
        /** Measured turret angle relative to the robot, degrees (+ = left / CCW). */
        public double turretDeg;
        public boolean volleyActive;
        public int volleyShots;
        public String volleyOutcome = "";
    }

    private ShootingModel model;
    private boolean calibration;
    private double speedOverride = Double.NaN;

    private State state = State.IDLE;
    private double pressTime, stateTime, fireTime;
    private double holdX, holdY, holdH;
    private double lockX = Double.NaN, lockY = Double.NaN, lockH = Double.NaN;
    private ShootingModel.Solution locked, provisional;
    private boolean volleySeen, fireEdge, cancelFeed, prepare;
    private String cancelReason = "", result = "No pose shot yet";
    private double aimGoodSince = Double.NaN, turretBadSince = Double.NaN;
    private double lastLatency = Double.NaN, lastTurret = Double.NaN, lastTurretTime = Double.NaN, turretRate;
    private final ArrayDeque<double[]> window = new ArrayDeque<>();
    private final List<String> events = new ArrayList<>();

    /** Model used for the next press. null disables pose shooting. Ignored mid-sequence. */
    public void setModel(ShootingModel model) { this.model = model; }
    public ShootingModel model() { return model; }

    /**
     * Calibration use only: aim from geometry (no region or knot requirement) and shoot at the given speed.
     * NaN returns to normal model-driven behavior.
     */
    public void setCalibrationSpeed(double speed) {
        calibration = Double.isFinite(speed);
        speedOverride = speed;
    }

    public void update(Inputs in) {
        fireEdge = false;
        cancelFeed = false;
        cancelReason = "";
        trackTurret(in);

        if (state == State.IDLE) {
            prepare = false;
            if (in.press) begin(in);
            return;
        }
        if (in.press) { cancel("Cancelled: Y pressed again", in); return; }
        if (in.cancelInput != null) { cancel("Cancelled by " + in.cancelInput, in); return; }
        String fault = readinessFault(in);
        if (fault != null) { cancel(fault, in); return; }
        if (in.now - pressTime > SEQUENCE_TIMEOUT_S) { cancel("Timeout: whole sequence over " + SEQUENCE_TIMEOUT_S + " s", in); return; }

        switch (state) {
            case SETTLING: settle(in); break;
            case AIMING: aimCheck(in); break;
            case FIRING: firing(in); break;
            default: break;
        }
    }

    private void begin(Inputs in) {
        if (!calibration && model == null) { refuse("No validated model: pose shooting unavailable"); return; }
        if (calibration && model == null) { refuse("No geometry loaded"); return; }
        if (!in.poseValid || !finite(in.x, in.y, in.heading)) { refuse("Refused: pose not valid"); return; }
        if (!in.referenceConfirmed) { refuse("Refused: field reference not confirmed"); return; }
        if (!in.turretValid) { refuse("Refused: turret zero not valid"); return; }
        ShootingModel.Solution s = solve(in.x, in.y, in.heading);
        if (!s.ok()) { refuse("Refused: " + s.reason); return; }
        holdX = in.x; holdY = in.y; holdH = in.heading;
        pressTime = in.now;
        provisional = s;
        locked = null;
        lockX = lockY = lockH = Double.NaN;
        volleySeen = false;
        aimGoodSince = turretBadSince = Double.NaN;
        window.clear();
        lastLatency = Double.NaN;
        enter(State.SETTLING, in.now, String.format(Locale.US, "press at (%.1f, %.1f, %.1f)", in.x, in.y, in.heading));
        prepare = true;
    }

    private void settle(Inputs in) {
        double dPos = Math.hypot(in.x - holdX, in.y - holdY), dH = Math.abs(ShootingModel.wrapDeg(in.heading - holdH));
        if (dPos > PUSH_ABORT_IN || dH > PUSH_ABORT_DEG) {
            cancel(String.format(Locale.US, "Cancelled: pushed %.1f in / %.1f deg from hold", dPos, dH), in);
            return;
        }
        ShootingModel.Solution live = solve(in.x, in.y, in.heading);
        if (live.ok()) provisional = live;   // pre-aim / pre-spin follow the live pose until the lock
        window.addLast(new double[]{in.now, in.x, in.y, in.heading});
        // Keep the newest sample at or before the window start, so the window always spans SETTLE_WINDOW_S.
        while (window.size() > 1 && second()[0] <= in.now - SETTLE_WINDOW_S + 1e-9) window.removeFirst();
        if (settled(in.now)) {
            double sx = 0, sy = 0, sh = 0; int n = 0;
            for (double[] w : window) { sx += w[1]; sy += w[2]; sh += ShootingModel.wrapDeg(w[3] - holdH); n++; }
            lockX = sx / n; lockY = sy / n; lockH = holdH + sh / n;
            ShootingModel.Solution s = solve(lockX, lockY, lockH);
            if (!s.ok()) { cancel("Refused at lock: " + s.reason, in); return; }
            locked = s;
            enter(State.AIMING, in.now, String.format(Locale.US, "locked (%.2f, %.2f, %.2f) d=%.1f turret=%.2f speed=%.0f",
                    lockX, lockY, lockH, s.distance, s.turretDeg, s.speed));
        } else if (in.now - stateTime > SETTLE_TIMEOUT_S) {
            cancel("Timeout: robot did not settle in " + SETTLE_TIMEOUT_S + " s", in);
        }
    }

    private double[] second() {
        java.util.Iterator<double[]> it = window.iterator();
        it.next();
        return it.next();
    }

    private boolean settled(double now) {
        if (window.isEmpty() || now - window.peekFirst()[0] < SETTLE_WINDOW_S - 1e-9) return false;
        for (double[] w : window)
            if (Math.hypot(w[1] - holdX, w[2] - holdY) > SETTLE_POS_IN
                    || Math.abs(ShootingModel.wrapDeg(w[3] - holdH)) > SETTLE_HEADING_DEG) return false;
        double[] a = window.peekFirst(), b = window.peekLast();
        double dt = b[0] - a[0];
        if (dt <= 0) return false;
        return Math.hypot(b[1] - a[1], b[2] - a[2]) / dt < SETTLE_SPEED_IN_S
                && Math.abs(ShootingModel.wrapDeg(b[3] - a[3])) / dt < SETTLE_TURN_DEG_S;
    }

    private void aimCheck(Inputs in) {
        double err = Math.abs(locked.turretDeg - in.turretDeg);
        if (err <= AIM_TOL_DEG && Math.abs(turretRate) < AIM_RATE_DEG_S) {
            if (Double.isNaN(aimGoodSince)) aimGoodSince = in.now;
            if (in.now - aimGoodSince >= AIM_DWELL_S - 1e-9) {
                fireEdge = true;
                fireTime = in.now;
                enter(State.FIRING, in.now, String.format(Locale.US, "fire, turret error %.2f deg", err));
                return;
            }
        } else aimGoodSince = Double.NaN;
        if (in.now - stateTime > AIM_TIMEOUT_S)
            cancel(String.format(Locale.US, "Timeout: turret %.1f deg from target after %.0f s", err, AIM_TIMEOUT_S), in);
    }

    private void firing(Inputs in) {
        if (in.volleyActive) volleySeen = true;
        if (in.volleyShots >= 1 && Double.isNaN(lastLatency)) lastLatency = in.now - pressTime;
        if (!volleySeen) {
            if (in.now - fireTime > VOLLEY_START_TIMEOUT_S) cancel("Volley did not start: " + in.volleyOutcome, in);
            return;
        }
        if (!in.volleyActive) {
            finishSequence("Done: " + in.volleyOutcome
                    + (Double.isFinite(lastLatency) ? String.format(Locale.US, ", first shot %.2f s after press", lastLatency) : ""), in.now);
            return;
        }
        double err = Math.abs(locked.turretDeg - in.turretDeg);
        if (err > AIM_TOL_DEG) {
            if (Double.isNaN(turretBadSince)) turretBadSince = in.now;
            if (in.now - turretBadSince >= TURRET_ERROR_ABORT_S - 1e-9)
                cancel(String.format(Locale.US, "Aborted: turret %.1f deg off target while firing", err), in);
        } else turretBadSince = Double.NaN;
    }

    /** Conditions re-checked every loop while a sequence is running. Returns a reason, or null if all hold. */
    private String readinessFault(Inputs in) {
        if (!in.poseValid || !finite(in.x, in.y, in.heading)) return "Aborted: pose not valid";
        if (!in.referenceConfirmed) return "Aborted: field reference lost";
        if (!in.turretValid) return "Aborted: turret zero not valid";
        if (model == null) return "Aborted: model unloaded";
        if (state == State.AIMING || state == State.FIRING) {
            double d = Math.hypot(in.x - lockX, in.y - lockY), h = Math.abs(ShootingModel.wrapDeg(in.heading - lockH));
            if (d > DRIFT_ABORT_IN || h > DRIFT_ABORT_DEG)
                return String.format(Locale.US, "Aborted: moved %.1f in / %.1f deg from locked pose", d, h);
        }
        return null;
    }

    private ShootingModel.Solution solve(double x, double y, double h) {
        if (!calibration) return model.evaluate(x, y, h);
        ShootingModel.Solution aim = model.aim(x, y, h);
        if (!aim.ok()) return aim;
        return new ShootingModel.Solution(ShootingModel.Status.OK, "calibration", aim.distance, aim.turretDeg, speedOverride);
    }

    private void trackTurret(Inputs in) {
        if (Double.isFinite(lastTurret) && in.now > lastTurretTime)
            turretRate = (in.turretDeg - lastTurret) / (in.now - lastTurretTime);
        lastTurret = in.turretDeg;
        lastTurretTime = in.now;
    }

    private void enter(State s, double now, String event) {
        state = s;
        stateTime = now;
        events.add(String.format(Locale.US, "%.3f,%s,%s", now, s, event.replace(',', ';')));
    }

    private void cancel(String reason, Inputs in) {
        cancelFeed = true;
        cancelReason = reason;
        prepare = false;
        result = reason;
        enter(State.IDLE, in.now, reason);
    }

    /**
     * Cancel from outside update(), for an input the OpMode must act on before this loop's update (GP1 LB
     * starting a waypoint). The caller stops the feed and releases the drivetrain itself.
     */
    public void abort(String reason, double now) {
        if (state == State.IDLE) return;
        prepare = false;
        result = reason;
        enter(State.IDLE, now, reason);
    }

    private void refuse(String reason) {
        result = reason;
        events.add(String.format(Locale.US, "%.3f,REFUSED,%s", lastTurretTime, reason.replace(',', ';')));
    }

    private void finishSequence(String reason, double now) {
        prepare = false;
        result = reason;
        enter(State.IDLE, now, reason);
    }

    private static boolean finite(double... v) {
        for (double d : v) if (!Double.isFinite(d)) return false;
        return true;
    }

    // ---------- Outputs ----------
    public State state() { return state; }
    public boolean active() { return state != State.IDLE; }
    /** Pose the drivetrain should hold, or null when the sequence does not own the drivetrain. */
    public double[] holdPose() { return active() ? new double[]{holdX, holdY, holdH} : null; }
    /** Turret target (robot-relative degrees) while active; NaN otherwise. */
    public double turretTargetDeg() {
        if (!active()) return Double.NaN;
        ShootingModel.Solution s = locked != null ? locked : provisional;
        return s == null ? Double.NaN : s.turretDeg;
    }
    /** Flywheel target while active: provisional (pre-spin) until the lock, then the locked speed. */
    public double flywheelTarget() {
        if (!active()) return Double.NaN;
        ShootingModel.Solution s = locked != null ? locked : provisional;
        return s == null ? Double.NaN : s.speed;
    }
    /** True while the flywheel should be pre-spun before the volley starts. */
    public boolean prepareWheel() { return prepare && active(); }
    /** One-loop edge that starts the volley. */
    public boolean fireEdge() { return fireEdge; }
    /** One-loop request to stop feeding immediately. */
    public boolean cancelFeed() { return cancelFeed; }
    public String cancelReason() { return cancelReason; }
    public String result() { return result; }
    public ShootingModel.Solution locked() { return locked; }
    public double lockedX() { return lockX; }
    public double lockedY() { return lockY; }
    public double lockedHeading() { return lockH; }
    /** Seconds from press to first detected shot of the last sequence; NaN if none. */
    public double lastLatency() { return lastLatency; }
    public List<String> drainEvents() {
        List<String> out = new ArrayList<>(events);
        events.clear();
        return out;
    }
}
