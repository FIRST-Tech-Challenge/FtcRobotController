package org.firstinspires.ftc.teamcode.testing;

import java.util.List;

/**
 * Pure math for {@link FlywheelCalibrationOpMode}: velocity-window plateau detection,
 * spool-up interpolation, RPM conversion, and the capped/not-capped verdict.
 *
 * <p>No Android imports: this class is JVM-unit-testable
 * ({@code FlywheelCalibrationMathTest}). All velocities are magnitudes in motor-shaft
 * ticks/sec; all times are seconds since the power step.
 */
final class FlywheelCalibrationMath {

    private FlywheelCalibrationMath() {
    }

    /** Motor-shaft RPM from motor-shaft ticks/sec ({@code ticksPerRev} counts per motor rev). */
    static double ticksPerSecToMotorRpm(double ticksPerSec, double ticksPerRev) {
        return ticksPerSec * 60.0 / ticksPerRev;
    }

    /**
     * Flywheel-shaft RPM from motor-shaft RPM. {@code gearRatio} is motor revs per flywheel
     * rev (2.0 means the flywheel spins at half the motor's RPM); 1.0 is a direct drive.
     */
    static double motorRpmToFlywheelRpm(double motorRpm, double gearRatio) {
        return motorRpm / gearRatio;
    }

    /** Mean velocity of samples with {@code from <= t <= to}; 0 if the window is empty. */
    static double windowAverage(List<double[]> samples, double from, double to) {
        double sum = 0;
        int count = 0;
        for (double[] sample : samples) {
            if (sample[0] >= from && sample[0] <= to) {
                sum += sample[1];
                count++;
            }
        }
        return count == 0 ? 0 : sum / count;
    }

    /**
     * True once the two most recent {@code windowSeconds} velocity windows agree to within
     * {@code tolerance} (relative); false while still spooling or while the prior window is
     * empty or non-positive. {@code now} is seconds since the power step.
     */
    static boolean isPlateaued(List<double[]> samples, double now, double windowSeconds, double tolerance) {
        double recent = windowAverage(samples, now - windowSeconds, now);
        double prior = windowAverage(samples, now - 2 * windowSeconds, now - windowSeconds);
        if (prior <= 0) {
            return false;
        }
        return Math.abs(recent - prior) / prior <= tolerance;
    }

    /**
     * Time at which the run first reached {@code fraction} of the plateau speed, linearly
     * interpolated between the bracketing samples; NaN if never reached.
     */
    static double timeToFraction(List<double[]> samples, double plateauTicksPerSec, double fraction) {
        double target = fraction * plateauTicksPerSec;
        for (int i = 1; i < samples.size(); i++) {
            double t0 = samples.get(i - 1)[0];
            double v0 = samples.get(i - 1)[1];
            double t1 = samples.get(i)[0];
            double v1 = samples.get(i)[1];
            if (v1 >= target && v0 < target && v1 > v0) {
                return t0 + (target - v0) * (t1 - t0) / (v1 - v0);
            }
        }
        return Double.NaN;
    }

    /** Outcome of comparing the commanded full-power target with the measured open-loop max. */
    enum CapVerdict {
        CAPPED, NOT_CAPPED
    }

    /**
     * Capped iff the ticks/sec the current constants command at power 1.0 sit more than
     * {@code tolerance} below the open-loop maximum the hardware actually reached; the
     * tolerance absorbs plateau-measurement noise and battery sag between runs.
     */
    static CapVerdict capVerdict(double openLoopMaxTicksPerSec, double commandedCapTicksPerSec, double tolerance) {
        return commandedCapTicksPerSec < (1.0 - tolerance) * openLoopMaxTicksPerSec
                ? CapVerdict.CAPPED : CapVerdict.NOT_CAPPED;
    }
}
