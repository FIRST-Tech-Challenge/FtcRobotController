package org.firstinspires.ftc.teamcode.methods;

/** Hold a manually chosen encoder angle relative to the chassis, including while driving. */
public final class ManualTurretPositionHold {
    // Integer steps avoid accumulating floating-point drift while adjusting by 0.05 degrees.
    private int toleranceSteps = (int)Math.round(TurretHoldControl.DEFAULT.toleranceDeg * 20);
    private boolean lastDecrease, lastIncrease;
    private double targetDeg = Double.NaN;
    private boolean jogging;

    public void reset(double encoderDeg) {
        targetDeg = encoderDeg;
        jogging = false;
    }

    /** Buttons held through START must be released before adjusting the tolerance. */
    public void primeToleranceButtons(boolean decrease, boolean increase) {
        lastDecrease = decrease;
        lastIncrease = increase;
    }

    public void updateToleranceButtons(boolean decrease, boolean increase) {
        if (decrease != increase) {
            if (decrease && !lastDecrease) toleranceSteps = Math.max(0, toleranceSteps - 1);
            if (increase && !lastIncrease) toleranceSteps = Math.min(30, toleranceSteps + 1);
        }
        lastDecrease = decrease;
        lastIncrease = increase;
    }

    public double toleranceDeg() {
        return toleranceSteps / 20.0;
    }

    /** Returns encoder-directed power; caller applies the measured motor sign. */
    public double update(double encoderDeg, double jogPower, boolean sensorsValid) {
        return update(encoderDeg, 0, jogPower, sensorsValid);
    }

    public double update(double encoderDeg, double velocityDegSec, double jogPower, boolean sensorsValid) {
        if (!sensorsValid || !Double.isFinite(encoderDeg) || !Double.isFinite(velocityDegSec) || !Double.isFinite(jogPower)) {
            reset(Double.NaN);
            return 0;
        }
        if (jogPower != 0) {
            targetDeg = encoderDeg;
            jogging = true;
            return CoordinateTurretControl.limitPower(encoderDeg, jogPower);
        }
        // Latch the release position, rather than returning to the position before manual aiming.
        // After a sensor fault, reacquire the current position instead of chasing a stale target.
        if (jogging || !Double.isFinite(targetDeg)) targetDeg = encoderDeg;
        jogging = false;
        if (targetDeg < CoordinateTurretControl.MIN_DEG || targetDeg > CoordinateTurretControl.MAX_DEG) {
            return 0;
        }
        return TurretHoldControl.power(TurretHoldControl.DEFAULT, targetDeg, encoderDeg, velocityDegSec, toleranceDeg());
    }

    public double targetDeg() {
        return targetDeg;
    }
}
