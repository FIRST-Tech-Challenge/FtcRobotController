package org.firstinspires.ftc.teamcode.control;

/**
 * Team 33541 shooter + supply controller. Plain Java (no FTC classes), so the exact same code
 * runs on the robot and in the simulator (tools/ShooterSim) that tuned it.
 *
 * - Shooter: PIDF on flywheel RPM, scaled for battery voltage, never driven backwards.
 * - Supply:  PIDF on supply output-shaft RPM.
 * - Pacing:  while shooting, the supply (and intake) feed speed is scaled by how close the
 *            flywheel is to its target. Full feed when the shooter is within gateHi of the
 *            target, stopped when it has dropped by gateLo or more, in between it slows down.
 *            So holding the feed button gives evenly spaced shots instead of a burst that
 *            drains the flywheel.
 * - Boost:   extra shooter power while feeding, so the flywheel starts recovering before the
 *            ball has slowed it down.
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
        /** Supply RPM while shooting (before pacing). */
        public double feedRpm;
        /** Supply RPM while collecting with the shooter off. */
        public double collectRpm;
        /** Pacing: full feed when shooter error <= gateHi, stopped when >= gateLo (fractions). */
        public double gateHi, gateLo;
        /** Extra shooter power at full feed. */
        public double boost;
        /** Shooter counts as READY within this fraction of the target. */
        public double readyTolerance = 0.05;

        /**
         * The gains the robot uses (ShooterBot33541, ShooterSysId33541), tuned in the
         * simulator (tools/shooter-sim). Paste new tuned values here.
         */
        public static Gains tuned() {
            Gains g = new Gains();
            // Shooter PIDF: RPM error -> power at 12 V.
            g.shooterKP = 0.046939;
            g.shooterKI = 0.000351;
            g.shooterKD = 0.0013222;
            g.shooterKF = 0.0000821;
            // Supply PIDF: supply output-shaft RPM error -> power at 12 V.
            g.supplyKP = 0.002378;
            g.supplyKI = 0.000870;
            g.supplyKD = 0.0;
            g.supplyKF = 0.0005714;
            // Supply never brakes while feeding, so it doesn't drag on a ball the flywheel has.
            g.supplyMinPower = 0.0;
            g.feedRpm = 719;      // supply RPM while shooting, before pacing
            g.collectRpm = 1000;  // supply RPM while collecting with the shooter off
            // Pacing: full feed when the shooter is within gateHi of target, stopped at gateLo below.
            g.gateHi = -0.004;
            g.gateLo = 0.066;
            g.boost = 0.041;      // extra shooter power while feeding at full pace
            return g;
        }

        public Gains copy() {
            Gains g = new Gains();
            g.shooterKP = shooterKP; g.shooterKI = shooterKI; g.shooterKD = shooterKD; g.shooterKF = shooterKF;
            g.shooterILimit = shooterILimit; g.shooterIZone = shooterIZone; g.shooterDFilter = shooterDFilter;
            g.supplyKP = supplyKP; g.supplyKI = supplyKI; g.supplyKD = supplyKD; g.supplyKF = supplyKF;
            g.supplyILimit = supplyILimit; g.supplyIZone = supplyIZone; g.supplyDFilter = supplyDFilter;
            g.supplyMinPower = supplyMinPower; g.feedRpm = feedRpm; g.collectRpm = collectRpm;
            g.gateHi = gateHi; g.gateLo = gateLo; g.boost = boost; g.readyTolerance = readyTolerance;
            return g;
        }
    }

    public static final double NOMINAL_VOLTAGE = 12.0;

    public final Gains gains;
    public final PIDFController shooterPid;
    public final PIDFController supplyPid;

    // Outputs of the last update().
    public double shooterPower, supplyPower, intakePower;
    /** 0..1: how much of the feed speed pacing allows right now. */
    public double feedFactor;
    public double supplyTargetRpm;
    public boolean ready;

    public ShooterFeedController(Gains g) {
        gains = g;
        shooterPid = new PIDFController(g.shooterKP, g.shooterKI, g.shooterKD, g.shooterKF,
                0.0, 1.0, g.shooterILimit, g.shooterIZone, g.shooterDFilter);
        supplyPid = new PIDFController(g.supplyKP, g.supplyKI, g.supplyKD, g.supplyKF,
                g.supplyMinPower, 1.0, g.supplyILimit, g.supplyIZone, g.supplyDFilter);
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

        // ---- Pacing ----
        double error = shooting ? (targetRpm - shooterRpm) / targetRpm : 0; // >0 = too slow
        if (!feedIn || feedReverse) {
            feedFactor = 0;
        } else if (!shooting) {
            feedFactor = 1;
        } else if (error <= gains.gateHi) {
            feedFactor = 1;
        } else if (error >= gains.gateLo) {
            feedFactor = 0;
        } else {
            feedFactor = (gains.gateLo - error) / (gains.gateLo - gains.gateHi);
        }
        ready = shooting && Math.abs(targetRpm - shooterRpm) <= targetRpm * gains.readyTolerance;

        // ---- Shooter ----
        if (shooting) {
            double p = shooterPid.update(targetRpm, shooterRpm, dt);
            if (feedIn && !feedReverse) p += gains.boost * feedFactor;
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
                supplyTargetRpm = gains.feedRpm * feedFactor;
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
            intakePower = feedIn ? feedFactor : 0;
        }
    }

    public void reset() {
        shooterPid.reset();
        supplyPid.reset();
        shooterPower = supplyPower = intakePower = feedFactor = supplyTargetRpm = 0;
        ready = false;
    }

    private static double clip(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
