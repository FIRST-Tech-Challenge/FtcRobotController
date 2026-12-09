package org.firstinspires.ftc.teamcode.aim;

import static org.firstinspires.ftc.teamcode.aim.AimConfig.*;

/**
 * Projectile math for one shot, as seen from the shooter (no robot motion here;
 * ShotSolver handles motion by moving the goal to a "virtual goal").
 *
 * The model is a no-drag parabola, corrected by SPEED_BIAS_TABLE, which you tune on the field.
 * It answers: for this distance and height, what wheel rpm and launch angle do we want, and,
 * given the rpm the wheel ACTUALLY has right now, where will the ball land and how long will it fly?
 *
 * That last part is what lets back-to-back shots score while the flywheel is still recovering:
 *  - adjustable hood: the hood angle is re-solved every loop for the measured wheel speed;
 *  - fixed hood: we predict the miss for the measured speed and only fire when it is inside the goal.
 */
public class ShotModel {

    public static final double G = 386.09;   // in/s^2

    /** Result of planning one shot. */
    public static class Plan {
        public boolean feasible;     // a parabola through the goal exists at the measured speed
        public double targetRpm;     // flywheel setpoint we want
        public double launchDeg;     // angle to command (adjustable) or the fixed angle
        public double exitSpeed;     // ball speed we expect right now (in/s)
        public double timeOfFlight;  // s, from release until the ball reaches goal height going down
        public double rangeMissIn;   // + = long, - = short, measured along the shot line
        public double entryDeg;      // how steeply the ball comes down at the goal (90 = straight down)
        public double exitHeightIn;  // ball center height at release
        public double exitForwardIn; // ball center ahead of the turret axis at release (along the shot)
    }

    // ------------------------------------------------------------------ conversions
    /** Flywheel surface speed (in/s) at a given flywheel rpm. */
    public static double flywheelSurface(double wheelRpm) {
        return Math.PI * FLYWHEEL_WHEEL_DIAMETER_IN * wheelRpm / 60.0;
    }

    /** Counter roller surface speed (in/s) at a given FLYWHEEL rpm (the roller turns faster). */
    public static double rollerSurface(double wheelRpm) {
        return Math.PI * COUNTER_ROLLER_DIAMETER_IN * COUNTER_ROLLER_SPEED_RATIO * wheelRpm / 60.0;
    }

    /**
     * Ball exit speed per in/s of flywheel surface speed.
     * The ball is pinched between two surfaces moving the same way, so (no slip) its center moves
     * at their average: (1 + roller/flywheel) / 2 = (1 + 0.778) / 2 = 0.889, times the slip factor.
     */
    public static double exitPerSurface() {
        double ratio = (COUNTER_ROLLER_DIAMETER_IN * COUNTER_ROLLER_SPEED_RATIO) / FLYWHEEL_WHEEL_DIAMETER_IN;
        return EXIT_SPEED_EFFICIENCY * (1.0 + ratio) / 2.0;
    }

    /**
     * Live speed trim from the TeleOp dpad (1.0 = none). It multiplies the bias table, so the hood
     * re-solves consistently: the code knows the ball really is that much slower or faster.
     */
    public static double speedTrim = 1.0;

    /** Speed multiplier at this distance: SPEED_BIAS_TABLE x the live trim. */
    public static double speedBias(double distance) {
        return interp(SPEED_BIAS_TABLE, distance) * speedTrim;
    }

    public static double exitSpeedFromRpm(double wheelRpm, double distance) {
        return flywheelSurface(wheelRpm) * exitPerSurface() / speedBias(distance);
    }

    public static double rpmForExitSpeed(double exitSpeed, double distance) {
        double surface = exitSpeed * speedBias(distance) / exitPerSurface();
        return surface * 60.0 / (Math.PI * FLYWHEEL_WHEEL_DIAMETER_IN);
    }

    /**
     * Backspin of the ball (rpm) with no slip: (flywheel surface - roller surface) / ball diameter.
     * Useful in telemetry: more backspin = more Magnus lift = the ball flies farther than the math says.
     * Raising the roller speed ratio toward 72/28 = 2.57 would remove the spin entirely.
     */
    public static double ballBackspinRpm(double wheelRpm) {
        double w = (flywheelSurface(wheelRpm) - rollerSurface(wheelRpm)) / BALL_DIAMETER_IN; // rad/s
        return w * 60.0 / (2.0 * Math.PI);
    }

    // ------------------------------------------------------------------ parabola helpers
    /** Speed needed to pass through (d, dz) at launch angle theta. NaN if impossible. */
    public static double requiredSpeed(double d, double dz, double thetaRad) {
        double c = Math.cos(thetaRad);
        double denom = 2.0 * c * c * (d * Math.tan(thetaRad) - dz);
        if (denom <= 0) return Double.NaN;
        return Math.sqrt(G * d * d / denom);
    }

    /** Smallest launch speed that can reach (d, dz) at any angle. */
    public static double minSpeed(double d, double dz) {
        return Math.sqrt(G * (dz + Math.hypot(d, dz)));
    }

    /** Launch angle(s) that pass through (d, dz) at speed v. Returns the root closest to preferRad. */
    public static double solveAngle(double v, double d, double dz, double preferRad) {
        double v2 = v * v;
        double disc = v2 * v2 - G * (G * d * d + 2.0 * dz * v2);
        if (disc < 0 || d <= 0) return Double.NaN;
        double s = Math.sqrt(disc);
        double high = Math.atan((v2 + s) / (G * d));
        double low  = Math.atan((v2 - s) / (G * d));
        return Math.abs(high - preferRad) < Math.abs(low - preferRad) ? high : low;
    }

    /** Time to reach height dz on the way DOWN. NaN if the ball never gets that high. */
    public static double descendTime(double v, double thetaRad, double dz) {
        double vy = v * Math.sin(thetaRad);
        double disc = vy * vy - 2.0 * G * dz;
        if (disc < 0) return Double.NaN;
        return (vy + Math.sqrt(disc)) / G;
    }

    // ------------------------------------------------------------------ planning
    /**
     * @param d           horizontal distance from turret axis to the (virtual) goal, in
     * @param goalZ       goal height above the floor, in
     * @param measuredRpm flywheel speed right now; pass a negative number to plan with the target rpm
     */
    public static Plan plan(double d, double goalZ, double measuredRpm) {
        // The ball does not leave from the flywheel axle. At release its center is (wheel radius +
        // ball radius) from the axle, perpendicular to its velocity: for launch angle theta that is
        // (-sin theta, +cos theta) when the ball rides over the wheel. So the exit point depends on
        // the launch angle, and the launch angle depends on the exit point: solve, then refine twice
        // (the effect is under an inch, so this converges at once).
        double theta = Math.toRadians(HAS_ADJUSTABLE_HOOD ? 60.0 : FIXED_LAUNCH_ANGLE_DEG);
        Plan p = null;
        for (int i = 0; i < 3; i++) {
            double[] e = exitOffset(theta);
            p = planFrom(d - e[0], goalZ - e[1], measuredRpm);
            p.exitHeightIn = e[1];
            p.exitForwardIn = e[0];
            theta = Math.toRadians(p.launchDeg);
        }
        return p;
    }

    /**
     * Ball center at release relative to the turret axis at floor level, for launch angle theta:
     * {forward along the shot (in), height above the floor (in)}.
     */
    public static double[] exitOffset(double theta) {
        double r = FLYWHEEL_WHEEL_DIAMETER_IN / 2.0 + BALL_DIAMETER_IN / 2.0 - BALL_SQUISH_IN;
        double sign = BALL_ABOVE_FLYWHEEL ? 1.0 : -1.0;
        double fwd = FLYWHEEL_AXLE_FORWARD_IN - sign * r * Math.sin(theta);
        double up  = FLYWHEEL_CENTER_HEIGHT_IN + sign * r * Math.cos(theta);
        return new double[]{fwd, up};
    }

    /**
     * Plan from the release point.
     * @param d  horizontal distance from the release point to the goal
     * @param dz goal height minus release height
     */
    private static Plan planFrom(double d, double dz, double measuredRpm) {
        Plan p = new Plan();
        double prefRad, vWant;
        if (HAS_ADJUSTABLE_HOOD) {
            // minimum speed to reach (d, dz) at all, then add headroom and take the low (flat) or high arc
            vWant = minSpeed(d, dz) * SPEED_HEADROOM;
            prefRad = solveAngle(vWant, d, dz, USE_LOW_ARC ? 0 : Math.PI / 2);   // low or high root
            // the arc needs more (or less) hood than we have: shoot at the limit and pick the speed for it
            double lo = Math.toRadians(HOOD_MIN_DEG), hi = Math.toRadians(HOOD_MAX_DEG);
            if (prefRad > hi || prefRad < lo) {
                prefRad = clamp(prefRad, lo, hi);
                double vAtLimit = requiredSpeed(d, dz, prefRad);
                if (!Double.isNaN(vAtLimit)) vWant = vAtLimit;
            }
        } else {
            prefRad = Math.toRadians(FIXED_LAUNCH_ANGLE_DEG);
            vWant = requiredSpeed(d, dz, prefRad);
        }

        // 1) what we WANT -> flywheel setpoint
        p.targetRpm = Double.isNaN(vWant) ? FLYWHEEL_MAX_RPM
                : Math.min(rpmForExitSpeed(vWant, d), FLYWHEEL_MAX_RPM);

        // 2) what we HAVE: exit speed from the measured wheel speed
        double rpmNow = measuredRpm < 0 ? p.targetRpm : measuredRpm;
        double v = exitSpeedFromRpm(rpmNow, d);
        p.exitSpeed = v;

        // 3) launch angle for the speed we have
        double theta = prefRad;
        if (HAS_ADJUSTABLE_HOOD) {
            double solved = solveAngle(v, d, dz, prefRad);   // stay on the same arc as the plan
            // too slow for any arc: use the angle that carries farthest (the miss shows "short")
            theta = Double.isNaN(solved) ? Math.atan(v * v / (G * Math.max(d, 1))) : solved;
            theta = clamp(theta, Math.toRadians(HOOD_MIN_DEG), Math.toRadians(HOOD_MAX_DEG));
        }
        p.launchDeg = Math.toDegrees(theta);

        // 4) where it lands at goal height, how long it flies, how steep it comes in
        double t = descendTime(v, theta, dz);
        if (Double.isNaN(t)) {
            p.feasible = false;
            p.rangeMissIn = -d;   // never reaches goal height: treat as very short
            // still give a reasonable flight time so the aiming math keeps working while spinning up
            double tNom = Double.isNaN(vWant) ? 1.0 : descendTime(vWant, prefRad, dz);
            p.timeOfFlight = Double.isNaN(tNom) ? 1.0 : tNom;
            return p;
        }
        double vx = v * Math.cos(theta);
        p.timeOfFlight = t;
        p.rangeMissIn = vx * t - d;
        double vyAtGoal = v * Math.sin(theta) - G * t;
        p.entryDeg = Math.toDegrees(Math.atan2(-vyAtGoal, vx));
        p.feasible = true;
        return p;
    }

    /**
     * Allowed long/short miss (in) from goal center, measured like rangeMissIn: horizontally, where
     * the ball crosses the height of the opening's center. The opening is tilted
     * GOAL_OPENING_TILT_DEG from horizontal and the ball comes down at entryDeg.
     *
     * The ball meets the opening's face at (entry + tilt) degrees. A horizontal miss d at center
     * height moves the crossing point along the face by d * sin(entry) / sin(entry + tilt), and the
     * ball's center must stay ball_radius / sin(entry + tilt) inside each edge. So:
     *   allowed d = (HEIGHT/2 * sin(entry + tilt) - ball_radius) / sin(entry)
     * Flat opening (tilt 0): HEIGHT/2 - r / sin(entry), steep entries best.
     * Vertical window (tilt 90): (HEIGHT/2 * cos(entry) - r) / sin(entry), flat entries best.
     */
    public static double allowedRangeMiss(double entryDeg) {
        double e = Math.toRadians(ShotModel.clamp(entryDeg, 5, 90));
        double hit = Math.sin(e + Math.toRadians(GOAL_OPENING_TILT_DEG));   // <= 0: hits the back
        if (hit <= 0.05) return 0;
        double slack = (GOAL_OPENING_HEIGHT_IN / 2.0 * hit - BALL_DIAMETER_IN / 2.0) / Math.sin(e);
        return Math.max(0, slack) * MISS_BUDGET_FRACTION;
    }

    /** Allowed left/right miss (in) from goal center. */
    public static double allowedLateralMiss() {
        return Math.max(0, (GOAL_OPENING_WIDTH_IN - BALL_DIAMETER_IN) / 2.0) * MISS_BUDGET_FRACTION;
    }

    // ------------------------------------------------------------------ small utilities
    /** Linear interpolation in a {x, y} table sorted by x; clamps at the ends. */
    public static double interp(double[][] table, double x) {
        if (x <= table[0][0]) return table[0][1];
        for (int i = 1; i < table.length; i++) {
            if (x <= table[i][0]) {
                double f = (x - table[i - 1][0]) / (table[i][0] - table[i - 1][0]);
                return table[i - 1][1] + f * (table[i][1] - table[i - 1][1]);
            }
        }
        return table[table.length - 1][1];
    }

    public static double clamp(double x, double lo, double hi) {
        return Math.max(lo, Math.min(hi, x));
    }
}
