package org.firstinspires.ftc.teamcode.control;

/**
 * Team 33541 shooter + supply controller. Plain Java (no FTC classes), so the exact same code
 * runs on the robot and in the simulator (tools/ShooterSim) that tuned it.
 *
 * - Shooter: PIDF on flywheel RPM, scaled for battery voltage, never driven backwards.
 * - Supply:  PIDF on supply output-shaft RPM. While feeding it holds one constant speed (no
 *            waiting for the shooter), so the balls go out as a steady, evenly spaced stream.
 * - Boost:   feedforward: extra shooter power while feeding, for the steady load of the
 *            balls, so the PID doesn't have to wait for the speed to drop before reacting.
 */
public class ShooterFeedController {

    /** All tunable numbers in one place (the simulator searches over these). */
    public static class Gains {
        // Shooter PIDF: RPM error -> motor power at 12 V.
        public double shooterKP, shooterKI, shooterKD, shooterKF;
        public double shooterILimit = 0.15, shooterIZone = 250, shooterDFilter = 0.7;
        // Supply PIDF: supply output-shaft RPM error -> motor power at 12 V.
        public double supplyKP, supplyKI, supplyKD, supplyKF;
        public double supplyILimit = 0.2, supplyIZone = 200, supplyDFilter = 0.5;
        /** Lowest supply power the PIDF may command (negative = may brake). */
        public double supplyMinPower = -1.0;
        /** Supply RPM while shooting. */
        public double feedRpm;
        /** Supply RPM while collecting with the shooter off. */
        public double collectRpm;
        /** Extra shooter power (at 12 V) while feeding. */
        public double boost;
        /** Shooter counts as READY within this fraction of the target. */
        public double readyTolerance = 0.05;

        /**
         * The gains the robot uses (ShooterBot33541, ShooterSysId33541), tuned in the
         * simulator (tools/shooter-sim) against the robot fitted from its SysId logs
         * (2026-12-15, two flywheels on the shooter motor: 3 shooter, 2 supply, 6 bursts at
         * 3000-6000 RPM, 25 g balls), for continuous feeding at full supply speed (no waiting
         * for the shooter). Paste new tuned values here.
         */
        public static Gains tuned() {
            Gains g = new Gains();
            // Shooter PIDF: RPM error -> power at 12 V.
            g.shooterKP = 0.000717891;
            g.shooterKI = 0.00206935;
            g.shooterKD = 0.00000646235;
            g.shooterKF = 0.000205945;
            // Supply PIDF: supply output-shaft RPM error -> power at 12 V.
            g.supplyKP = 0.00368989;
            g.supplyKI = 0.00506872;
            g.supplyKD = 0.0;
            g.supplyKF = 0.000602084;
            // The supply may brake (negative power) to hold its speed.
            g.supplyMinPower = -1.0;
            g.feedRpm = 1150;     // supply RPM while shooting
            g.collectRpm = 1000;  // supply RPM while collecting with the shooter off
            g.boost = 0.1859;     // extra shooter power while feeding
            return g;
        }

        public Gains copy() {
            Gains g = new Gains();
            g.shooterKP = shooterKP; g.shooterKI = shooterKI; g.shooterKD = shooterKD; g.shooterKF = shooterKF;
            g.shooterILimit = shooterILimit; g.shooterIZone = shooterIZone; g.shooterDFilter = shooterDFilter;
            g.supplyKP = supplyKP; g.supplyKI = supplyKI; g.supplyKD = supplyKD; g.supplyKF = supplyKF;
            g.supplyILimit = supplyILimit; g.supplyIZone = supplyIZone; g.supplyDFilter = supplyDFilter;
            g.supplyMinPower = supplyMinPower; g.feedRpm = feedRpm; g.collectRpm = collectRpm;
            g.boost = boost; g.readyTolerance = readyTolerance;
            return g;
        }
    }

    public static final double NOMINAL_VOLTAGE = 12.0;

    public final Gains gains;
    public final PIDFController shooterPid;
    public final PIDFController supplyPid;

    // Outputs of the last update().
    public double shooterPower, supplyPower, intakePower;
    public double supplyTargetRpm;
    public boolean ready;

    public ShooterFeedController(Gains g) {
        gains = g;
        // PID output is in "power at 12 V"; it's scaled for the battery and only then clipped to
        // 1, so the cap here must be above 1 or a charged battery (> 12 V) could never reach
        // full power.
        shooterPid = new PIDFController(g.shooterKP, g.shooterKI, g.shooterKD, g.shooterKF,
                0.0, NOMINAL_VOLTAGE / 6.0, g.shooterILimit, g.shooterIZone, g.shooterDFilter);
        supplyPid = new PIDFController(g.supplyKP, g.supplyKI, g.supplyKD, g.supplyKF,
                g.supplyMinPower * NOMINAL_VOLTAGE / 6.0, NOMINAL_VOLTAGE / 6.0,
                g.supplyILimit, g.supplyIZone, g.supplyDFilter);
    }

    /**
     * @param dt          seconds since last call
     * @param shooterOn   shooter switched on
     * @param targetRpm   shooter target RPM
     * @param feedIn      feed button held (run intake + supply forward)
     * @param feedReverse reverse button held (clear a jam; bypasses everything)
     * @param shooterRpm  measured flywheel RPM
     * @param supplyRpm   measured supply output-shaft RPM
     * @param voltage     battery voltage
     */
    public void update(double dt, boolean shooterOn, double targetRpm, boolean feedIn,
                       boolean feedReverse, double shooterRpm, double supplyRpm, double voltage) {
        double comp = NOMINAL_VOLTAGE / Math.max(voltage, 6.0);
        boolean shooting = shooterOn && targetRpm > 0;

        boolean feeding = feedIn && !feedReverse;
        ready = shooting && Math.abs(targetRpm - shooterRpm) <= targetRpm * gains.readyTolerance;

        // ---- Shooter ----
        if (shooting) {
            double p = shooterPid.update(targetRpm, shooterRpm, dt);
            if (feeding) p += gains.boost;
            shooterPower = clip(p * comp, 0.0, 1.0);
        } else {
            shooterPid.reset();
            shooterPower = 0;
        }

        // ---- Supply + intake ----
        if (feedReverse) {
            supplyPid.reset();
            supplyTargetRpm = 0;
            supplyPower = -1.0;
            intakePower = -1.0;
        } else {
            if (!feedIn) {
                supplyTargetRpm = 0;
            } else if (shooting) {
                supplyTargetRpm = gains.feedRpm;
            } else {
                supplyTargetRpm = gains.collectRpm;
            }
            if (supplyTargetRpm <= 0 && !feedIn) {
                supplyPid.reset();
                supplyPower = 0; // BRAKE holds the balls
            } else {
                supplyPower = clip(supplyPid.update(supplyTargetRpm, supplyRpm, dt) * comp,
                        gains.supplyMinPower, 1.0);
            }
            intakePower = feedIn ? 1.0 : 0;
        }
    }

    public void reset() {
        shooterPid.reset();
        supplyPid.reset();
        shooterPower = supplyPower = intakePower = supplyTargetRpm = 0;
        ready = false;
    }

    private static double clip(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
