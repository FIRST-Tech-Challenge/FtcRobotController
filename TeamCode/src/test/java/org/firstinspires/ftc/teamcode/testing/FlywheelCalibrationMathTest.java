package org.firstinspires.ftc.teamcode.testing;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Unit tests for {@link FlywheelCalibrationMath}, the pure math behind
 * FlywheelCalibrationOpMode.
 *
 * <p>Numbers are realistic: {@code Shooter.flywheelSpeedRpm = 4414} motor-shaft RPM =
 * 2060 ticks/s at 28 ticks/rev, the value being recalibrated for the new flywheel and
 * gearing. A regression here changes the calibration number the team copies into Shooter
 * or the capped/not-capped verdict printed on the Driver Station.
 */
@DisplayName("FlywheelCalibrationMath")
public class FlywheelCalibrationMathTest {

    private static final double TICKS_PER_REV = 28;

    // ------------------------------------------------------------------
    // RPM conversion

    @Test
    @DisplayName("2060 ticks/s at 28 ticks/rev is the 4414 motor RPM the constant encodes")
    public void ticksPerSecToMotorRpm_matchesThe4414Provenance() {
        assertEquals(4414.2857, FlywheelCalibrationMath.ticksPerSecToMotorRpm(2060, TICKS_PER_REV), 1e-3);
    }

    @Test
    @DisplayName("2:1 motor:flywheel gearing halves the flywheel RPM, not doubles it")
    public void motorRpmToFlywheelRpm_reductionHalvesNotDoubles() {
        assertEquals(2500, FlywheelCalibrationMath.motorRpmToFlywheelRpm(5000, 2.0), 1e-9);
        assertEquals(5000, FlywheelCalibrationMath.motorRpmToFlywheelRpm(5000, 1.0), 1e-9);
    }

    // ------------------------------------------------------------------
    // Capped / not-capped verdict

    @Test
    @DisplayName("a 2060 ticks/s cap against a 2790 ticks/s max is CAPPED")
    public void capVerdict_understatedConstantIsCapped() {
        assertEquals(FlywheelCalibrationMath.CapVerdict.CAPPED,
                FlywheelCalibrationMath.capVerdict(2790, 2060, 0.05));
    }

    @Test
    @DisplayName("a cap within tolerance of the max, or above it, is not a cap")
    public void capVerdict_capAtOrAboveMaxIsNotCapped() {
        assertEquals(FlywheelCalibrationMath.CapVerdict.NOT_CAPPED,
                FlywheelCalibrationMath.capVerdict(2790, 2790 * 0.96, 0.05)); // 4% under: inside tolerance
        assertEquals(FlywheelCalibrationMath.CapVerdict.NOT_CAPPED,
                FlywheelCalibrationMath.capVerdict(2790, 3000, 0.05)); // overstates: a different failure
    }

    @Test
    @DisplayName("the tolerance boundary itself is not a cap (strictly-below comparison)")
    public void capVerdict_exactToleranceBoundaryIsNotCapped() {
        assertEquals(FlywheelCalibrationMath.CapVerdict.NOT_CAPPED,
                FlywheelCalibrationMath.capVerdict(2000, 1900, 0.05));
        assertEquals(FlywheelCalibrationMath.CapVerdict.CAPPED,
                FlywheelCalibrationMath.capVerdict(2000, 1899.99, 0.05));
    }

    // ------------------------------------------------------------------
    // Plateau detection

    @Test
    @DisplayName("still-rising velocity is not a plateau")
    public void isPlateaued_spoolingIsNotPlateaued() {
        List<double[]> ramp = new ArrayList<>();
        for (int i = 0; i <= 20; i++) {
            ramp.add(new double[]{i * 0.1, i * 100}); // 0 -> 2000 ticks/s over 2 s
        }
        assertFalse(FlywheelCalibrationMath.isPlateaued(ramp, 2.0, 1.0, 0.005));
    }

    @Test
    @DisplayName("two agreeing 1 s windows at speed is a plateau")
    public void isPlateaued_flatWindowsIsPlateaued() {
        List<double[]> flat = new ArrayList<>();
        for (int i = 0; i <= 30; i++) {
            flat.add(new double[]{i * 0.1, 2000});
        }
        assertTrue(FlywheelCalibrationMath.isPlateaued(flat, 3.0, 1.0, 0.005));
    }

    @Test
    @DisplayName("an empty or zero prior window is not a plateau")
    public void isPlateaued_zeroPriorWindowIsNotPlateaued() {
        List<double[]> start = Arrays.asList(new double[]{0.0, 0.0}, new double[]{0.1, 500});
        assertFalse(FlywheelCalibrationMath.isPlateaued(start, 0.1, 1.0, 0.005));
    }

    // ------------------------------------------------------------------
    // Window averaging

    @Test
    @DisplayName("window average is the mean of the samples inside the window, inclusive")
    public void windowAverage_meansSamplesInsideWindow() {
        List<double[]> s = Arrays.asList(
                new double[]{0.5, 100},
                new double[]{1.0, 200},
                new double[]{1.5, 300},
                new double[]{2.0, 400});
        assertEquals(250, FlywheelCalibrationMath.windowAverage(s, 1.0, 1.5), 1e-9); // 200 + 300
        assertEquals(0, FlywheelCalibrationMath.windowAverage(s, 5.0, 6.0), 1e-9);   // empty window
    }

    // ------------------------------------------------------------------
    // Spool-up interpolation

    @Test
    @DisplayName("t63 of a linear 2 s ramp to 2000 ticks/s is 2.26 s")
    public void timeToFraction_interpolatesLinearRamp() {
        List<double[]> ramp = new ArrayList<>();
        for (int i = 0; i <= 40; i++) {
            double t = i * 0.1;
            double v = t <= 1 ? 0 : Math.min(2000, 1000 * (t - 1));
            ramp.add(new double[]{t, v});
        }
        assertEquals(2.26, FlywheelCalibrationMath.timeToFraction(ramp, 2000, 0.63), 1e-9);
    }

    @Test
    @DisplayName("a fraction never reached stays NaN")
    public void timeToFraction_neverReachedIsNaN() {
        List<double[]> s = Arrays.asList(new double[]{0, 100}, new double[]{1, 100});
        assertTrue(Double.isNaN(FlywheelCalibrationMath.timeToFraction(s, 2000, 0.63)));
    }
}
