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
 * - Maxed out: if the shooter is at full power and has stopped speeding up below its target
 *            (low battery, target too high), pacing measures against the speed it can
 *            actually reach instead, so feeding doesn't stall waiting for a speed that will
 *            never come.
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
        /** Maxed out: at full power for this long (s) while rising less than plateauRise... */
        public double plateauTime = 0.3;
        /** ...of the target (fraction) means the shooter can't go any faster. */
        public double plateauRise = 0.02;
        /** Any power below this means the PID is no longer asking for more: not maxed out. */
        public double releasePower = 0.95;

        /**
         * The gains the robot uses (ShooterBot33541, ShooterSysId33541), tuned in the
         * simulator (tools/shooter-sim) against the robot fitted from its SysId logs
         * (2026-12-15: 2 shooter, 1 supply, 1 burst at 3000 RPM, 25 g balls), with the
         * full-battery power cap and maxed-out pacing fixes. Paste new tuned
         * values here.
         */
        public static Gains tuned() {
            Gains g = new Gains();
            // Shooter PIDF: RPM error -> power at 12 V.
            g.shooterKP = 0.0302571;
            g.shooterKI = 0.00127762;
            g.shooterKD = 0.000622100;
            g.shooterKF = 0.000175639;
            // Supply PIDF: supply output-shaft RPM error -> power at 12 V.
            g.supplyKP = 0.00220781;
            g.supplyKI = 0.00263077;
            g.supplyKD = 0.0;
            g.supplyKF = 0.000538152;
            // The supply may brake (negative power) to hold its speed.
            g.supplyMinPower = -1.0;
            g.feedRpm = 1150;     // supply RPM while shooting, before pacing (= as fast as it goes)
            g.collectRpm = 1000;  // supply RPM while collecting with the shooter off
            // Pacing: full feed when the shooter is within gateHi of target, stopped at gateLo below.
            g.gateHi = -0.0231;
            g.gateLo = 0.0823;
            g.boost = 0.0613;      // extra shooter power while feeding at full pace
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
            g.plateauTime = plateauTime; g.plateauRise = plateauRise;
            g.releasePower = releasePower;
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
    /** True while the shooter is at full power and can't reach its target. */
    public boolean maxedOut;
    /** The speed the shooter tops out at while maxedOut, RPM. */
    public double reachableRpm = Double.POSITIVE_INFINITY;

    // Maxed-out detection state
    private double fullPowerTime = 0, windowStartRpm = 0;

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

        // ---- Maxed out? (uses the shooter power of the previous loop) ----
        updateMaxedOut(dt, shooting, targetRpm, shooterRpm);

        // ---- Pacing ----
        // Measured against the target. When maxed out, against the speed it can reach instead,
        // set so that being back at that speed counts as full feed (error = gateHi).
        double paceRpm = maxedOut ? Math.min(targetRpm, reachableRpm / (1 - gains.gateHi)) : targetRpm;
        double error = shooting ? (paceRpm - shooterRpm) / paceRpm : 0; // >0 = too slow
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

    /**
     * Watches for the shooter sitting at full power without getting faster. Checked in windows
     * of plateauTime: a window that changed by less than plateauRise of the target marks it maxed out
     * at the current speed. While maxed out the PID keeps asking for more than full power, so
     * any loop below releasePower means the shooter has caught up: no longer maxed out.
     */
    private void updateMaxedOut(double dt, boolean shooting, double targetRpm, double shooterRpm) {
        if (!shooting) {
            clearMaxedOut();
            return;
        }
        if (shooterPower >= 0.999) {
            if (fullPowerTime == 0) windowStartRpm = shooterRpm;
            fullPowerTime += dt;
            if (fullPowerTime >= gains.plateauTime) {
                // Flat (not rising, and not a ball pulling it down either) and below target.
                double change = shooterRpm - windowStartRpm;
                if (Math.abs(change) < gains.plateauRise * targetRpm && shooterRpm < targetRpm) {
                    maxedOut = true;
                    reachableRpm = shooterRpm;
                }
                fullPowerTime = 0; // next window
            }
        } else {
            fullPowerTime = 0;
            if (shooterPower < gains.releasePower) {
                maxedOut = false;
                reachableRpm = Double.POSITIVE_INFINITY;
            }
        }
    }

    private void clearMaxedOut() {
        maxedOut = false;
        reachableRpm = Double.POSITIVE_INFINITY;
        fullPowerTime = 0;
    }

    public void reset() {
        shooterPid.reset();
        supplyPid.reset();
        shooterPower = supplyPower = intakePower = feedFactor = supplyTargetRpm = 0;
        ready = false;
        clearMaxedOut();
    }

    private static double clip(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
