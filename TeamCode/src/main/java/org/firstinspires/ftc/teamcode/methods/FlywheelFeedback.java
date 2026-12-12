package org.firstinspires.ftc.teamcode.methods;

/** One encoder sample feeds smooth regulation and fast transient recovery. No raw fallback for readiness. */
public final class FlywheelFeedback {
    public static final double WINDOW_SECONDS = .200;
    private final FlywheelPositionVelocity position = new FlywheelPositionVelocity(WINDOW_SECONDS);
    private double smooth = Double.NaN, fast = Double.NaN, time = Double.NaN;
    private double lastTransient = Double.NEGATIVE_INFINITY;
    private boolean recovering;

    public void reset() {
        position.reset();
        smooth = fast = time = Double.NaN;
        lastTransient = Double.NEGATIVE_INFINITY;
        recovering = false;
    }

    public void update(double now, int encoderPosition, double sdkVelocity, double encoderSign) {
        if (!Double.isFinite(sdkVelocity) || Math.abs(encoderSign) != 1 || !Double.isFinite(now)) {
            reset();
            return;
        }
        time = now;
        fast = encoderSign * sdkVelocity;
        smooth = encoderSign * position.update(now, encoderPosition);
        if (!Double.isFinite(smooth)) recovering = false;
    }

    /** Fast feedback during large errors; switch back only after a fresh, recovered smooth window. */
    public double controlVelocity(double target) {
        if (!Double.isFinite(smooth) || !Double.isFinite(fast) || !Double.isFinite(target)) return Double.NaN;
        if (Math.abs(target - fast) >= SynchronizedFeed.SHOT_DROP) {
            recovering = true;
            lastTransient = time;
        }
        if (recovering && time - lastTransient >= WINDOW_SECONDS
                && position.windowStartSeconds() >= lastTransient
                && Math.abs(target - fast) <= 25 && Math.abs(target - smooth) <= 25) recovering = false;
        return recovering ? fast : smooth;
    }

    public double smooth() { return smooth; }
    public double fast() { return fast; }
    public double spanSeconds() { return position.spanSeconds(); }
    public double centerAgeSeconds() { return position.centerAgeSeconds(); }
    public double windowStartSeconds() { return position.windowStartSeconds(); }
    public boolean recovering() { return recovering; }
}
