package org.firstinspires.ftc.teamcode.methods;

/** Five seconds of alignment input, then stop before capturing the forward encoder offset. */
public final class TeleOpReferenceReset {
    public enum State { IDLE, ALIGNING, SETTLING }
    public static final double ALIGN_SECONDS = 5;
    private State state = State.IDLE;
    private double deadline, quietSince = Double.NaN, lastTime = Double.NaN;

    public void begin(double now) {
        if (!Double.isFinite(now)) throw new IllegalArgumentException("Invalid reset time");
        state = State.ALIGNING;
        deadline = now + ALIGN_SECONDS;
        quietSince = Double.NaN;
        lastTime = now;
    }

    /** A true result authorizes capturing the current raw encoder count exactly once. */
    public boolean update(double now, double speedDegS, boolean motorValid) {
        if (!active()) return false;
        if (!Double.isFinite(now) || now < lastTime) {
            state = State.SETTLING;
            quietSince = Double.NaN;
            return false;
        }
        lastTime = now;
        if (state == State.ALIGNING && now >= deadline) {
            state = State.SETTLING;
            quietSince = Double.NaN;
        }
        if (state != State.SETTLING) return false;
        if (!motorValid || !Double.isFinite(speedDegS) || Math.abs(speedDegS) >= 2) {
            quietSince = Double.NaN;
            return false;
        }
        if (!Double.isFinite(quietSince)) quietSince = now;
        if (now - quietSince < .150) return false;
        state = State.IDLE;
        return true;
    }

    public boolean active() { return state != State.IDLE; }
    public State state() { return state; }
    public double remaining(double now) { return Math.max(0, deadline - now); }

    public double jogPower(boolean left, boolean right, boolean motorValid) {
        return state == State.ALIGNING ? ManualTurretJog.encoderPower(left, right, motorValid) : 0;
    }

    public void cancel() { state = State.IDLE; quietSince = lastTime = Double.NaN; }
}
