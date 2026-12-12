package org.firstinspires.ftc.teamcode.methods;

import java.util.Locale;

public final class ShootingModelRegression {
    static void check(boolean ok, String message) { if (!ok) throw new AssertionError(message); }
    static void near(double a, double b, double tol, String what) {
        check(Double.isFinite(a) && Math.abs(a - b) <= tol, what + ": expected " + b + " got " + a);
    }

    static ShootingModel sample() {
        return ShootingModel.initialGeometry().withKnots(
                new double[]{28, 40, 52, 64, 84}, new double[]{1450, 1480, 1520, 1580, 1700}, new double[]{8, 8, 8, 8, 8});
    }

    public static void main(String[] args) {
        ShootingModel g = ShootingModel.initialGeometry();
        double tx = ShootingModel.INITIAL_TARGET_X, ty = ShootingModel.INITIAL_TARGET_Y;

        // Geometry and sign conventions: + turret = LEFT/counterclockwise, pivot 2.25 in behind center.
        ShootingModel.Solution s = g.aim(tx, ty - 30, 90);
        near(s.turretDeg, 0, 1e-9, "Target straight ahead"); near(s.distance, 32.25, 1e-9, "Pivot behind center adds distance");
        double offAxis = Math.toDegrees(Math.atan2(30, 2.25));   // pivot sits 2.25 in behind center, along -X
        near(g.aim(tx, ty - 30, 0).turretDeg, offAxis, 1e-9, "Facing +X, target to the left");
        near(g.aim(tx, ty - 30, 180).turretDeg, -offAxis, 1e-9, "Facing -X, target to the right");
        near(g.aim(tx, ty - 30, -170).turretDeg, g.aim(tx, ty - 30, 190).turretDeg, 1e-9, "Heading wraparound");
        near(g.aim(tx, ty - 30, 90 + 359).turretDeg, g.aim(tx, ty - 30, 89).turretDeg, 1e-9, "Heading beyond 360");
        near(g.aim(tx + 30, ty, 90).turretDeg, offAxis, 1e-9, "Target to the left at heading 90");
        check(g.aim(tx, ty - 30, -90).status == ShootingModel.Status.UNREACHABLE, "Target behind the robot is unreachable");
        check(g.aim(Double.NaN, 0, 0).status == ShootingModel.Status.INVALID_POSE, "NaN pose rejected");
        check(g.aim(tx, ty + 2.25, 90).status == ShootingModel.Status.INVALID_POSE, "Pivot on the target rejected");

        // The Dec 11 close-side waypoint bank (CLOSE): inside the region, reachable, and its recorded turret angles agree with
        // geometry within the spread seen across the 20 in cell opening (max |offset| 5.7 deg).
        double worst = 0;
        for (ShootingWaypoints.Point p : ShootingWaypoints.CLOSE) {
            check(g.inRegion(p.x, p.y), "Waypoint " + p.id + " inside region");
            ShootingModel.Solution a = g.aim(p.x, p.y, p.headingDeg);
            check(a.ok(), "Waypoint " + p.id + " reachable: " + a.reason);
            worst = Math.max(worst, Math.abs(a.turretDeg - p.turretDeg));
        }
        check(worst < 6.5, "Recorded turret angles within 6.5 deg of geometry, worst " + worst);
        check(!g.inRegion(72, 72) && !g.inRegion(140, 40) && !g.inRegion(5, 60), "Hive and far field are outside");
        check(g.inRegion(60.5, 27) && !g.inRegion(60.5, 33), "Margin extends 4 in beyond the hull");
        double[] need = g.requiredDistanceRange();
        check(need[0] > 25 && need[0] < 32 && need[1] > 78 && need[1] < 86,
                String.format(Locale.US, "Required coverage %.1f-%.1f in", need[0], need[1]));

        // Speed model: exact at knots, linear between, refuses extrapolation by default.
        ShootingModel m = sample();
        for (int i = 0; i < m.knotCount(); i++) near(m.speedAt(m.knotDistance(i)), m.knotSpeed(i), 1e-9, "Knot " + i);
        near(m.speedAt(46), 1500, 1e-9, "Midpoint is linear");
        check(Double.isNaN(m.speedAt(27.9)) && Double.isNaN(m.speedAt(84.1)), "No silent extrapolation");
        ShootingModel ext = new ShootingModel(tx, ty, -2.25, 0, 0, new double[]{28, 40, 52, 64, 84},
                new double[]{1450, 1480, 1520, 1580, 1700}, new double[5], ShootingModel.INITIAL_REGION, 4, 2);
        near(ext.speedAt(86), 1700 + 2 * 120.0 / 20, 1e-9, "Explicit extrapolation allowance is linear");
        check(Double.isNaN(ext.speedAt(86.1)), "Allowance is bounded");
        check(g.evaluate(60, 20, 90).status == ShootingModel.Status.EXTRAPOLATION, "Aim-only geometry never gives a speed");
        check(m.evaluate(72, 72, 90).status == ShootingModel.Status.OUT_OF_REGION, "Outside region refused");
        ShootingModel narrow = ShootingModel.initialGeometry().withKnots(new double[]{40, 52, 64}, new double[]{1480, 1520, 1580}, new double[3]);
        ShootingModel.Solution far = narrow.evaluate(128.56, 14.2, 88);
        check(far.status == ShootingModel.Status.EXTRAPOLATION && far.reason.contains("EXTRAPOLATION"), "Beyond last knot refused: " + far.reason);
        ShootingModel.Solution ok = m.evaluate(59.53, 15.2, 93);
        check(ok.ok() && Double.isFinite(ok.speed) && Double.isFinite(ok.turretDeg), "Inside region and knots: " + ok.reason);
        check(m.evaluate(60, 20, -90).status == ShootingModel.Status.UNREACHABLE, "Facing away is unreachable even in region");

        // Model problems.
        check(m.problems().isEmpty(), "Sample model is usable: " + m.problems());
        check(!narrow.problems().isEmpty(), "Knots that do not cover the region are rejected");
        check(!g.problems().isEmpty(), "Geometry without knots is not a usable model");
        ShootingModel gap = g.withKnots(new double[]{28, 50, 70, 84}, new double[]{1450, 1500, 1600, 1700}, new double[4]);
        check(gap.problems().toString().contains("apart"), "Gap over 20 in rejected: " + gap.problems());
        ShootingModel dip = g.withKnots(new double[]{28, 40, 52, 64, 84}, new double[]{1550, 1490, 1520, 1600, 1790}, new double[5]);
        check(dip.problems().isEmpty(), "Close-range dip (fixed launch angle) is allowed: " + dip.problems());
        ShootingModel steep = g.withKnots(new double[]{28, 40, 52, 64, 84}, new double[]{1450, 1480, 1700, 1580, 1700}, new double[5]);
        check(steep.problems().toString().contains("/in"), "Implausibly steep knot rejected: " + steep.problems());
        ShootingModel slow = g.withKnots(new double[]{28, 40, 52, 64, 84}, new double[]{1100, 1480, 1520, 1580, 1700}, new double[5]);
        check(slow.problems().toString().contains("outside"), "Implausible speed rejected");
        boolean threw = false;
        try { g.withKnots(new double[]{40, 40}, new double[]{1, 2}, new double[2]); } catch (IllegalArgumentException e) { threw = true; }
        check(threw, "Duplicate knot distance rejected");

        // Fingerprint: stable, and any behavior-affecting change alters it.
        String f = m.fingerprint();
        check(f.equals(sample().fingerprint()) && f.length() == 16, "Fingerprint stable");
        String[] variants = {
                new ShootingModel(tx + .1, ty, -2.25, 0, 0, k(), v(), u(), ShootingModel.INITIAL_REGION, 4, 0).fingerprint(),
                new ShootingModel(tx, ty, -2.0, 0, 0, k(), v(), u(), ShootingModel.INITIAL_REGION, 4, 0).fingerprint(),
                new ShootingModel(tx, ty, -2.25, 0, .5, k(), v(), u(), ShootingModel.INITIAL_REGION, 4, 0).fingerprint(),
                m.withMargin(5).fingerprint(),
                new ShootingModel(tx, ty, -2.25, 0, 0, k(), v(), u(), ShootingModel.INITIAL_REGION, 4, 1).fingerprint(),
                g.withKnots(new double[]{28, 40, 52, 64, 84}, new double[]{1450, 1481, 1520, 1580, 1700}, u()).fingerprint(),
                g.withKnots(new double[]{28, 41, 52, 64, 84}, v(), u()).fingerprint(),
                new ShootingModel(tx, ty, -2.25, 0, 0, k(), v(), u(), shifted(), 4, 0).fingerprint()};
        for (String x : variants) check(!x.equals(f), "Behavior change must change fingerprint");
        check(g.withKnots(k(), v(), new double[]{1, 2, 3, 4, 5}).fingerprint().equals(f), "Uncertainty is metadata only");

        // Dense sweep: setpoints are continuous across the supported region.
        double maxSpeedStep = 0, maxTurretStep = 0; int cells = 0;
        for (double x = 8; x <= 136; x += .5)
            for (double y = 4; y <= 34; y += .5) {
                ShootingModel.Solution a = m.evaluate(x, y, 88), b = m.evaluate(x + .5, y, 88), c = m.evaluate(x, y + .5, 88);
                if (!a.ok()) continue;
                cells++;
                for (ShootingModel.Solution n : new ShootingModel.Solution[]{b, c}) {
                    if (!n.ok()) continue;
                    maxSpeedStep = Math.max(maxSpeedStep, Math.abs(n.speed - a.speed));
                    maxTurretStep = Math.max(maxTurretStep, Math.abs(n.turretDeg - a.turretDeg));
                }
            }
        check(cells > 1500, "Sweep covered the region: " + cells);
        check(maxSpeedStep < 4.5 && maxTurretStep < 1.2, String.format(Locale.US,
                "No jumps: worst 0.5 in step %.2f ticks/s, %.2f deg", maxSpeedStep, maxTurretStep));
        System.out.printf(Locale.US, "ShootingModel geometry, region (%.1f-%.1f in), knots, refusals, fingerprint and continuity passed%n",
                need[0], need[1]);
    }
    static double[] k() { return new double[]{28, 40, 52, 64, 84}; }
    static double[] v() { return new double[]{1450, 1480, 1520, 1580, 1700}; }
    static double[] u() { return new double[]{8, 8, 8, 8, 8}; }
    static double[][] shifted() {
        double[][] r = new double[ShootingModel.INITIAL_REGION.length][];
        for (int i = 0; i < r.length; i++) r[i] = ShootingModel.INITIAL_REGION[i].clone();
        r[0][0] += .5; return r;
    }
}
