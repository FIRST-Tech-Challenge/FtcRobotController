package org.firstinspires.ftc.teamcode.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

/**
 * Pins the calibration-facing seam of {@link Shooter} used by FlywheelCalibrationOpMode's
 * capped/not-capped verdict: what the closed loop commands at full power, and that the
 * power fraction the validation drives is clipped the same way teleop clips it.
 *
 * <p>Constants mirror Shooter's tuning values (they are the spec under test), the same
 * discipline as {@link ShooterFlywheelFailsafeTest}:
 * <ul>
 *   <li>{@code flywheelSpeedRpm = 4414} (motor-shaft RPM)</li>
 *   <li>{@code FLYWHEEL_RPM_2_CLICKS_PER_SECOND_CONVERSION = 28/60}</li>
 *   <li>{@code minFlywheelPower = 0.1}, {@code maxFlywheelPower = 1.0}</li>
 * </ul>
 *
 * <p>The Shooter instances take null motor/servo: nothing under test touches hardware.
 */
@DisplayName("Shooter calibration seam")
public class ShooterCalibrationTest {

    // Mirror of Shooter's tuning constants (the spec under test)
    private static final double FLYWHEEL_SPEED_RPM = 4414;
    private static final double RPM_TO_TICKS_PER_SEC = 28.0 / 60.0;
    private static final double MIN_FLYWHEEL_POWER = 0.1;
    private static final double MAX_FLYWHEEL_POWER = 1.0;

    @Test
    @DisplayName("full power commands 4414 RPM worth of motor-shaft ticks/s (2060)")
    public void fullPowerTarget_matches4414RpmAt28TicksPerRev() {
        Shooter shooter = new Shooter(null, null);
        assertEquals(FLYWHEEL_SPEED_RPM * RPM_TO_TICKS_PER_SEC,
                shooter.fullPowerTargetTicksPerSecond(), 1e-9);
    }

    @Test
    @DisplayName("setFlywheelPower clips to the teleop range so validation commands 1.0, never more")
    public void setFlywheelPower_clipsToTeleopRange() {
        Shooter shooter = new Shooter(null, null);
        shooter.setFlywheelPower(2.0);
        assertEquals(MAX_FLYWHEEL_POWER, shooter.flywheelPower, 1e-9);
        shooter.setFlywheelPower(0.0);
        assertEquals(MIN_FLYWHEEL_POWER, shooter.flywheelPower, 1e-9);
    }
}
