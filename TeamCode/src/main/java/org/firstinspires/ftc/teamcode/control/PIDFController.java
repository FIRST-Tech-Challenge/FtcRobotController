package org.firstinspires.ftc.teamcode.control;

/**
 * Team 33541 PIDF controller (proportional + integral + derivative + feedforward).
 *
 *   output = kF * target  +  kP * error  +  kI * integral(error)  -  kD * d(measurement)/dt
 *
 * - Feedforward (kF) does most of the work for a flywheel: the power needed to hold a speed.
 * - P corrects the remaining error, I removes steady-state error, D damps overshoot.
 * - D acts on the measurement, not the error, so changing the target doesn't cause a spike.
 * - The derivative is low-pass filtered, because encoder velocity is noisy.
 * - Anti-windup: the integral only builds when the error is within integralZone of the
 *   target (so it doesn't pile up during spin-up), is clamped, and stops growing while the
 *   output is saturated in the same direction as the error.
 *
 * Units are whatever you feed in; for the shooter, target and measurement are RPM and the
 * output is motor power.
 */
public class PIDFController {

    public double kP;
    public double kI;
    public double kD;
    public double kF;

    private final double outputMin;
    private final double outputMax;
    /** Largest contribution (in output units) the I term may make. */
    private final double integralLimit;
    /** Only integrate while |error| is below this (0 = always integrate). */
    private final double integralZone;
    /** 0 = no filtering, closer to 1 = smoother but slower derivative. */
    private final double derivativeFilter;

    private double integral = 0;
    private double lastMeasurement = 0;
    private double filteredDerivative = 0;
    private boolean hasLast = false;

    // Last computed terms, for telemetry.
    private double lastP, lastI, lastD, lastF, lastOutput;

    public PIDFController(double kP, double kI, double kD, double kF,
                          double outputMin, double outputMax,
                          double integralLimit, double integralZone, double derivativeFilter) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
        this.outputMin = outputMin;
        this.outputMax = outputMax;
        this.integralLimit = integralLimit;
        this.integralZone = integralZone;
        this.derivativeFilter = derivativeFilter;
    }

    /**
     * @param target      desired value
     * @param measurement current value
     * @param dt          seconds since the last call
     * @return output, clamped to [outputMin, outputMax]
     */
    public double update(double target, double measurement, double dt) {
        double error = target - measurement;

        // Derivative on measurement, filtered.
        double rawDerivative = 0;
        if (hasLast && dt > 0) {
            rawDerivative = (measurement - lastMeasurement) / dt;
        }
        filteredDerivative = derivativeFilter * filteredDerivative
                + (1 - derivativeFilter) * rawDerivative;
        lastMeasurement = measurement;
        hasLast = true;

        lastF = kF * target;
        lastP = kP * error;
        lastD = -kD * filteredDerivative;

        // Integrate, then check whether this would push a saturated output further.
        boolean inZone = integralZone <= 0 || Math.abs(error) < integralZone;
        double newIntegral = inZone ? integral + error * dt : integral;
        double iTerm = kI * newIntegral;
        double unclamped = lastF + lastP + iTerm + lastD;
        boolean saturatedHigh = unclamped > outputMax && error > 0;
        boolean saturatedLow = unclamped < outputMin && error < 0;
        if (!saturatedHigh && !saturatedLow) {
            integral = newIntegral;
        }
        if (kI != 0) {
            double maxIntegral = integralLimit / Math.abs(kI);
            integral = Math.max(-maxIntegral, Math.min(maxIntegral, integral));
        }
        lastI = kI * integral;

        lastOutput = Math.max(outputMin, Math.min(outputMax, lastF + lastP + lastI + lastD));
        return lastOutput;
    }

    /** Clear the integral and derivative history (call when the mechanism is turned off). */
    public void reset() {
        integral = 0;
        filteredDerivative = 0;
        hasLast = false;
        lastP = lastI = lastD = lastF = lastOutput = 0;
    }

    public double getP() { return lastP; }
    public double getI() { return lastI; }
    public double getD() { return lastD; }
    public double getF() { return lastF; }
    public double getOutput() { return lastOutput; }
}
