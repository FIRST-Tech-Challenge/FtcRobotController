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
        if (targetRpm <= 0) {
            flywheel.setPower(0);
            return;
        }
        double rpm = rpm();
        double err = targetRpm - rpm;
        double power;
        if (err > FLYWHEEL_BOOST_BAND_RPM) {
            power = 1.0;                                  // recover as fast as possible
        } else {
            double volts = battery.getVoltage();
            double comp = volts > 6 ? 12.0 / volts : 1.0;
            power = (FLYWHEEL_KV * targetRpm + FLYWHEEL_KP * err) * comp;
        }
        flywheel.setPower(ShotModel.clamp(power, 0, 1));  // never brake the wheel with reverse power
    }

    public void stop() {
        targetRpm = 0;
        flywheel.setPower(0);
    }
}
