package org.firstinspires.ftc.teamcode.aim;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import static org.firstinspires.ftc.teamcode.aim.AimConfig.*;

/**
 * Flywheel speed control plus the (optional) adjustable hood.
 *
 * Flywheel: voltage-compensated feedforward + P, with a full-power "boost" whenever the wheel is
 * well below target. The boost is what shortens the recovery after each ball (bang-bang style),
 * and the feedforward + P holds speed steadily once it is back.
 */
public class Shooter {

    private final DcMotorEx flywheel;
    private final Servo hood;              // null if the hood is fixed
    private final VoltageSensor battery;
    private double targetRpm = 0;
    private double integral = 0;           // accumulated power correction (I term), in power units
    private long lastNanos = 0;

    public Shooter(HardwareMap hw) {
        flywheel = hw.get(DcMotorEx.class, FLYWHEEL_MOTOR);
        flywheel.setDirection(FLYWHEEL_REVERSED ? DcMotorSimple.Direction.REVERSE
                                                : DcMotorSimple.Direction.FORWARD);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        hood = HAS_ADJUSTABLE_HOOD ? hw.get(Servo.class, HOOD_SERVO) : null;
        battery = hw.voltageSensor.iterator().next();
    }

    /** Measured wheel speed (wheel rpm, not motor rpm). */
    public double rpm() {
        return flywheel.getVelocity() / FLYWHEEL_TICKS_PER_REV * 60.0 * FLYWHEEL_GEAR_RATIO;
    }

    public void setTargetRpm(double rpm) {
        targetRpm = ShotModel.clamp(rpm, 0, FLYWHEEL_MAX_RPM);
    }

    public double targetRpm() { return targetRpm; }

    /** Diagnostics: power sent, current drawn, and which hub/port the configured name maps to. */
    public String diagnostics() {
        return String.format("power %.2f  current %.2f A  port %d on %s",
                flywheel.getPower(), flywheel.getCurrent(CurrentUnit.AMPS),
                flywheel.getPortNumber(), flywheel.getConnectionInfo());
    }

    /** Raw servo position for calibration only (AimTuner). */
    public void setHoodServo(double position) {
        if (hood != null) hood.setPosition(ShotModel.clamp(position, 0, 1));
    }

    public void setHoodAngle(double launchDeg) {
        if (hood == null) return;
        double a = ShotModel.clamp(launchDeg, HOOD_MIN_DEG, HOOD_MAX_DEG);
        double f = (a - HOOD_ANGLE_A_DEG) / (HOOD_ANGLE_B_DEG - HOOD_ANGLE_A_DEG);
        hood.setPosition(ShotModel.clamp(HOOD_SERVO_A + f * (HOOD_SERVO_B - HOOD_SERVO_A), 0, 1));
    }

    /** Call once per loop. */
    public void update() {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0 : Math.min((now - lastNanos) / 1e9, 0.1);
        lastNanos = now;
        if (targetRpm <= 0) {
            integral = 0;
            flywheel.setPower(0);
            return;
        }
        double rpm = rpm();
        double err = targetRpm - rpm;
        double power;
        if (err > FLYWHEEL_BOOST_BAND_RPM) {
            power = 1.0;                                  // recover as fast as possible; hold the I term
        } else {
            double volts = battery.getVoltage();
            double comp = volts > 6 ? 12.0 / volts : 1.0;
            // The I term removes the steady-state error P alone leaves when KV underestimates the
            // power needed (friction, counter roller): without it the wheel settles ~100 rpm low.
            double ff = FLYWHEEL_KV * targetRpm + FLYWHEEL_KP * err;
            double next = ShotModel.clamp(integral + FLYWHEEL_KI * err * dt,
                                          -FLYWHEEL_I_MAX, FLYWHEEL_I_MAX);
            double unclamped = (ff + next) * comp;
            // Anti-windup: don't keep integrating in the direction the output is already saturated.
            if (!((unclamped > 1 && err > 0) || (unclamped < 0 && err < 0))) integral = next;
            power = (ff + integral) * comp;
        }
        flywheel.setPower(ShotModel.clamp(power, 0, 1));  // never brake the wheel with reverse power
    }

    public void stop() {
        targetRpm = 0;
        integral = 0;
        flywheel.setPower(0);
    }
}
