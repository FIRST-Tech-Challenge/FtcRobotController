package org.firstinspires.ftc.teamcode.aim;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import static org.firstinspires.ftc.teamcode.aim.AimConfig.*;

/**
 * Turret position control with feedforward.
 *
 * Gearing: 60 T pinion -> 153 T ring, so the turret turns 60/153 of a motor turn.
 *   ticks per turret degree = 384.5 * 2.55 / 360 = 2.72  (about 0.37 deg per tick)
 *   top turret speed        = 435 rpm / 2.55 = 171 rpm = 1024 deg/s
 *
 * Control law (motor power, scaled for battery voltage):
 *   power = kV*targetVel + kA*targetAccel + kS*sign + kP*(targetAngle - angle) + kD*(targetVel - vel)
 *
 * The kV*targetVel term is what keeps the turret locked on while the robot spins: targetVel
 * includes minus the robot's turn rate, so the turret is already turning the other way before
 * any error builds up. The P and D terms only clean up what is left.
 */
public class Turret {

    private final DcMotorEx motor;
    private final VoltageSensor battery;

    private double targetDeg = TURRET_START_DEG;   // unwrapped, inside the soft limits
    private double targetVelDps = 0;
    private double targetAccDps2 = 0;
    private boolean limited = false;

    private double lastFieldAimRad = Double.NaN;
    private long lastNanos = 0;
    private double filtAimRate = 0;     // rad/s, field-frame aim direction rate
    private double lastFfVel = 0;

    public Turret(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, TURRET_MOTOR);
        motor.setDirection(TURRET_MOTOR_REVERSED ? DcMotorSimple.Direction.REVERSE
                                                 : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // we run our own loop; encoder still reads
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        battery = hw.voltageSensor.iterator().next();
    }

    public static double ticksPerDeg() {
        return TURRET_TICKS_PER_MOTOR_REV * TURRET_GEAR_RATIO / 360.0;
    }

    /** Current turret angle relative to the robot, unwrapped (can be beyond +-180). */
    public double angleDeg() {
        return TURRET_START_DEG + motor.getCurrentPosition() / ticksPerDeg();
    }

    public double velocityDps() {
        return motor.getVelocity() / ticksPerDeg();
    }

    /**
     * Aim at the solver's answer. Call once per loop.
     * @param sol   solution from ShotSolver
     * @param omega robot turn rate (rad/s) from the Pinpoint
     */
    public void aim(ShotSolver.Solution sol, double omega) {
        long now = System.nanoTime();

        // --- feedforward speed: how fast the field-frame aim direction is turning, minus robot turn rate
        if (!Double.isNaN(lastFieldAimRad) && lastNanos != 0) {
            double dt = (now - lastNanos) * 1e-9;
            if (dt > 1e-4 && dt < 0.2) {
                double rate = ShotSolver.wrapRad(sol.fieldAimRad - lastFieldAimRad) / dt;
                filtAimRate = AIM_RATE_FILTER * filtAimRate + (1 - AIM_RATE_FILTER) * rate;
                double ffVel = Math.toDegrees(filtAimRate - omega);
                targetAccDps2 = (ffVel - lastFfVel) / dt;
                lastFfVel = ffVel;
                targetVelDps = ffVel;
            }
        }
        lastFieldAimRad = sol.fieldAimRad;
        lastNanos = now;

        setTarget(sol.turretTargetDeg);
        update();
    }

    /**
     * Pick which "copy" of the wrapped target angle to drive to. With more than 360 deg of travel,
     * an angle can often be reached two ways (e.g. +170 or -190). Choose the one nearest the
     * current target that is inside the soft limits, so the turret never swings the long way
     * around unless it must.
     */
    public void setTarget(double wrappedDeg) {
        double best = Double.NaN;
        for (int k = -3; k <= 3; k++) {
            double cand = wrappedDeg + 360.0 * k;
            if (cand < TURRET_MIN_DEG || cand > TURRET_MAX_DEG) continue;
            if (Double.isNaN(best) || Math.abs(cand - targetDeg) < Math.abs(best - targetDeg)) best = cand;
        }
        if (Double.isNaN(best)) {          // out of reach (range < 360): park at the closer limit
            double toMin = Math.abs(ShotSolver.wrapDeg(wrappedDeg - TURRET_MIN_DEG));
            double toMax = Math.abs(ShotSolver.wrapDeg(wrappedDeg - TURRET_MAX_DEG));
            best = toMin < toMax ? TURRET_MIN_DEG : TURRET_MAX_DEG;
            limited = true;
            targetVelDps = 0;
        } else {
            limited = false;
        }
        // big jump = we are unwinding; don't apply the tracking feedforward during the swing
        if (Math.abs(best - targetDeg) > 90) {
            targetVelDps = 0;
            targetAccDps2 = 0;
        }
        targetDeg = best;
    }

    /** Run the control loop toward the current target. */
    public void update() {
        double angle = angleDeg();
        double vel = velocityDps();
        double err = targetDeg - angle;

        double power = TURRET_KV * targetVelDps
                + TURRET_KA * targetAccDps2
                + TURRET_KP * err
                + TURRET_KD * (targetVelDps - vel);
        if (Math.abs(err) > TURRET_DEADBAND_DEG) power += Math.signum(err) * TURRET_KS;
        else if (Math.abs(targetVelDps) > 1) power += Math.signum(targetVelDps) * TURRET_KS;

        // hard stop protection: never drive further past a soft limit
        if ((angle >= TURRET_MAX_DEG && power > 0) || (angle <= TURRET_MIN_DEG && power < 0)) power = 0;

        double volts = battery.getVoltage();
        if (volts > 6) power *= 12.0 / volts;
        motor.setPower(ShotModel.clamp(power, -TURRET_MAX_POWER, TURRET_MAX_POWER));
    }

    /** Manual power for testing only (AimTuner). Still refuses to drive past the soft limits. */
    public void setRawPower(double power) {
        double angle = angleDeg();
        if ((angle >= TURRET_MAX_DEG && power > 0) || (angle <= TURRET_MIN_DEG && power < 0)) power = 0;
        motor.setPower(ShotModel.clamp(power, -1, 1));
    }

    public int ticks() {
        return motor.getCurrentPosition();
    }

    public void stop() {
        motor.setPower(0);
    }

    public double errorDeg()    { return targetDeg - angleDeg(); }
    public double targetDeg()   { return targetDeg; }
    public double targetVelDps(){ return targetVelDps; }
    public boolean atLimit()    { return limited; }

    /** True if some copy of this wrapped angle (deg, robot frame) is inside the soft limits. */
    public static boolean canReach(double wrappedDeg) {
        for (int k = -3; k <= 3; k++) {
            double cand = wrappedDeg + 360.0 * k;
            if (cand >= TURRET_MIN_DEG && cand <= TURRET_MAX_DEG) return true;
        }
        return false;
    }

    /**
     * Forget the aim-direction rate. Call when the aim point jumps (e.g. switching between the
     * robot's own position and the zone-entry point), so the jump isn't read as a fast turn.
     */
    public void resetAimRate() {
        lastFieldAimRad = Double.NaN;
        filtAimRate = 0;
        lastFfVel = 0;
        targetVelDps = 0;
        targetAccDps2 = 0;
    }
}
