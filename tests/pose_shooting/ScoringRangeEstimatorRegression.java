package org.firstinspires.ftc.teamcode.methods;

import java.util.Locale;
import java.util.Random;

public final class ScoringRangeEstimatorRegression {
    static void check(boolean ok, String message) { if (!ok) throw new AssertionError(message); }
    static ScoringRangeEstimator.Volley v(double s, int hit, int sh, int lg) { return new ScoringRangeEstimator.Volley(s, hit, sh, lg, 0, 0, 0); }

    /** Simulate a station: each ball scores if speed + noise lies inside [lo, hi]. */
    static int[] simulate(ScoringRangeEstimator e, double lo, double hi, double noise, Random r) {
        int volleys = 0;
        while (volleys < 20) {
            double s = e.nextSpeed();
            if (Double.isNaN(s)) break;
            int hit = 0, sh = 0, lg = 0;
            for (int b = 0; b < 4; b++) {
                double eff = s + noise * r.nextGaussian();
                if (eff < lo) sh++; else if (eff > hi) lg++; else hit++;
            }
            e.add(new ScoringRangeEstimator.Volley(s, hit, sh, lg, 0, 0, 0));
            volleys++;
        }
        return new int[]{volleys};
    }

    public static void main(String[] args) {
        // Deterministic walk-through: prior inside a 1460-1530 range.
        ScoringRangeEstimator e = new ScoringRangeEstimator(1497);
        check(e.status() == ScoringRangeEstimator.Status.NEW && e.nextSpeed() == 1495, "Starts at rounded prior");
        e.add(v(1495, 4, 0, 0));
        check(e.nextSpeed() == 1465, "No short edge yet: step down");
        e.add(v(1465, 4, 0, 0));
        check(e.nextSpeed() == 1435, "Still in range: keep stepping down");
        e.add(v(1435, 0, 4, 0));
        check(e.shortEdge()[0] == 1435 && e.shortEdge()[1] == 1465, "Short edge bracketed");
        check(e.nextSpeed() == 1525, "Then search upward for the long edge");
        e.add(v(1525, 3, 0, 1));
        check(e.nextSpeed() == 1555, "One long ball is still IN");
        e.add(v(1555, 0, 0, 4));
        check(e.status() == ScoringRangeEstimator.Status.CONFIRMED && e.accepted(), "Both edges within 30: " + e.summary());
        check(Math.abs(e.center() - (1450 + 1540) / 2.0) < 1e-9 && e.uncertainty() == 15, "Center from edge midpoints: " + e.summary());
        check(e.nextSpeed() == 1450 || e.nextSpeed() == 1540, "Refines the wider bracket");
        e.add(v(1450, 3, 1, 0));
        e.add(v(1540, 1, 0, 3));
        check(e.status() == ScoringRangeEstimator.Status.PRECISE && Double.isNaN(e.nextSpeed()), "Precise stops: " + e.summary());
        e.undoLast();
        check(e.volleys().size() == 6 && e.status() == ScoringRangeEstimator.Status.CONFIRMED, "Undo removes the last volley");

        // One-sided ranges are never accepted (endpoint stations need both edges).
        ScoringRangeEstimator open = new ScoringRangeEstimator(1600);
        for (double s = 1600; s <= 1720; s += 30) open.add(v(s, 4, 0, 0));
        open.add(v(1570, 0, 4, 0));
        check(open.longEdge() == null && !open.accepted() && Double.isNaN(open.center()), "Open long edge is not accepted");

        // Contradictions: MIXED volley or SHORT above IN -> NOISY, repeat once, then stop for review.
        ScoringRangeEstimator noisy = new ScoringRangeEstimator(1500);
        noisy.add(v(1500, 2, 1, 1));
        check(noisy.status() == ScoringRangeEstimator.Status.NOISY && noisy.nextSpeed() == 1500, "Mixed volley is repeated");
        noisy.add(v(1500, 2, 1, 1));
        check(Double.isNaN(noisy.nextSpeed()) && !noisy.accepted(), "Second contradiction stops for review");
        ScoringRangeEstimator bad = new ScoringRangeEstimator(1500);
        bad.add(v(1500, 4, 0, 0)); bad.add(v(1530, 0, 4, 0));
        check(bad.inconsistent() && bad.status() == ScoringRangeEstimator.Status.NOISY, "SHORT faster than IN is inconsistent");
        ScoringRangeEstimator lat = new ScoringRangeEstimator(1500);
        lat.add(new ScoringRangeEstimator.Volley(1500, 2, 0, 0, 2, 0, 0));
        check(lat.volleys().get(0).outcome() == ScoringRangeEstimator.Outcome.INCOMPLETE && lat.nextSpeed() == 1500,
                "Lateral misses do not classify speed; the volley is repeated");

        // Simulated stations: range width 60-80, prior error up to +/-40, ball-to-ball noise 8 ticks/s.
        Random r = new Random(11);
        int trials = 2000, accepted = 0, totalVolleys = 0, worst = 0; double worstErr = 0;
        for (int t = 0; t < trials; t++) {
            double c = 1450 + 250 * r.nextDouble(), w = 60 + 20 * r.nextDouble();
            ScoringRangeEstimator est = new ScoringRangeEstimator(c + 40 * (2 * r.nextDouble() - 1));
            int n = simulate(est, c - w / 2, c + w / 2, 8, r)[0];
            totalVolleys += n; worst = Math.max(worst, n);
            if (est.accepted()) { accepted++; worstErr = Math.max(worstErr, Math.abs(est.center() - c)); }
        }
        double rate = accepted / (double) trials, mean = totalVolleys / (double) trials;
        check(rate >= .9, "Accepted in >=90% of simulated stations: " + rate);
        check(worstErr <= 20, "Accepted centers within 20 ticks/s of truth, worst " + worstErr);
        check(worst <= ScoringRangeEstimator.MAX_VOLLEYS, "Volley cap respected: " + worst);
        System.out.printf(Locale.US, "ScoringRangeEstimator bracketing, refinement, undo, contradictions and simulation passed "
                + "(accepted %.1f%%, mean %.1f volleys, worst center error %.1f)%n", 100 * rate, mean, worstErr);
    }
}
