package org.firstinspires.ftc.teamcode.methods;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Adaptive scoring-range search for one calibration station. SDK-free.
 *
 * Each volley is fired at one flywheel speed and every ball is labeled. A volley is SHORT if 2+ balls land
 * short, LONG if 2+ land long, IN if 3+ score with at most one short and one long, and MIXED if it has both
 * short and long balls. The short edge lies between the fastest SHORT volley and the slowest IN volley; the
 * long edge between the fastest IN volley and the slowest LONG volley. The station's knot is the midpoint of
 * the two edge estimates. Both edges must be bracketed: a range open on one side is never trusted.
 */
public final class ScoringRangeEstimator {
    public enum Status { NEW, SEARCHING, CONFIRMED, PRECISE, NOISY, CAPPED }
    public enum Outcome { SHORT, IN, LONG, MIXED, INCOMPLETE }

    /** Search step, refinement target, and volley cap per station. */
    public static final double STEP = 30, CONFIRM_WIDTH = 30, PRECISE_WIDTH = 15;
    public static final int MAX_VOLLEYS = 8;
    /** Speeds are rounded to this step so repeated volleys group together. */
    public static final double ROUND = 5;

    public static final class Volley {
        public final double speed;
        public final int hit, shortBalls, longBalls, lateral, other, notFired;
        public Volley(double speed, int hit, int shortBalls, int longBalls, int lateral, int other, int notFired) {
            this.speed = speed; this.hit = hit; this.shortBalls = shortBalls; this.longBalls = longBalls;
            this.lateral = lateral; this.other = other; this.notFired = notFired;
        }
        public Outcome outcome() {
            if (shortBalls > 0 && longBalls > 0) return Outcome.MIXED;
            if (shortBalls >= 2) return Outcome.SHORT;
            if (longBalls >= 2) return Outcome.LONG;
            if (hit >= 3) return Outcome.IN;
            return Outcome.INCOMPLETE;
        }
    }

    private final List<Volley> volleys = new ArrayList<>();
    private final double prior;

    /** prior: starting speed estimate (from confirmed neighbor stations, else the old waypoint data). */
    public ScoringRangeEstimator(double prior) {
        if (!Double.isFinite(prior) || prior < ShootingModel.MIN_SPEED || prior > ShootingModel.MAX_SPEED)
            throw new IllegalArgumentException("Invalid prior " + prior);
        this.prior = round(prior);
    }

    public void add(Volley v) { volleys.add(v); }
    public void undoLast() { if (!volleys.isEmpty()) volleys.remove(volleys.size() - 1); }
    public List<Volley> volleys() { return Collections.unmodifiableList(volleys); }
    public double prior() { return prior; }

    private List<Double> speeds(Outcome o) {
        List<Double> out = new ArrayList<>();
        for (Volley v : volleys) if (v.outcome() == o) out.add(v.speed);
        Collections.sort(out);
        return out;
    }

    /** {lo, hi} speeds bracketing the short edge, or null. */
    public double[] shortEdge() {
        List<Double> in = speeds(Outcome.IN), sh = speeds(Outcome.SHORT);
        if (in.isEmpty() || sh.isEmpty()) return null;
        double hi = in.get(0), lo = Double.NEGATIVE_INFINITY;
        for (double s : sh) if (s < hi) lo = Math.max(lo, s);
        return Double.isInfinite(lo) ? null : new double[]{lo, hi};
    }

    /** {lo, hi} speeds bracketing the long edge, or null. */
    public double[] longEdge() {
        List<Double> in = speeds(Outcome.IN), lg = speeds(Outcome.LONG);
        if (in.isEmpty() || lg.isEmpty()) return null;
        double lo = in.get(in.size() - 1), hi = Double.POSITIVE_INFINITY;
        for (double s : lg) if (s > lo) hi = Math.min(hi, s);
        return Double.isInfinite(hi) ? null : new double[]{lo, hi};
    }

    /** True when results contradict each other: a SHORT volley faster than an IN one, LONG slower than IN, or MIXED. */
    public boolean inconsistent() {
        List<Double> in = speeds(Outcome.IN), sh = speeds(Outcome.SHORT), lg = speeds(Outcome.LONG);
        if (!speeds(Outcome.MIXED).isEmpty()) return true;
        if (in.isEmpty()) return !sh.isEmpty() && !lg.isEmpty() && sh.get(sh.size() - 1) >= lg.get(0);
        for (double s : sh) if (s >= in.get(0) && s <= in.get(in.size() - 1)) return true;
        for (double s : lg) if (s >= in.get(0) && s <= in.get(in.size() - 1)) return true;
        for (double s : sh) if (s > in.get(in.size() - 1)) return true;
        for (double s : lg) if (s < in.get(0)) return true;
        return false;
    }

    /** Range center (ticks/s), or NaN until both edges are bracketed. */
    public double center() {
        double[] s = shortEdge(), l = longEdge();
        if (s == null || l == null) return Double.NaN;
        return ((s[0] + s[1]) / 2 + (l[0] + l[1]) / 2) / 2;
    }

    /** Half the combined bracket width: the center's worst-case error from bracketing alone. */
    public double uncertainty() {
        double[] s = shortEdge(), l = longEdge();
        if (s == null || l == null) return Double.NaN;
        return ((s[1] - s[0]) + (l[1] - l[0])) / 4;
    }

    /** Estimated scoring-range width (ticks/s), or NaN. */
    public double rangeWidth() {
        double[] s = shortEdge(), l = longEdge();
        if (s == null || l == null) return Double.NaN;
        return (l[0] + l[1]) / 2 - (s[0] + s[1]) / 2;
    }

    public Status status() {
        if (volleys.isEmpty()) return Status.NEW;
        if (inconsistent()) return Status.NOISY;
        double[] s = shortEdge(), l = longEdge();
        if (s != null && l != null) {
            double w = Math.max(s[1] - s[0], l[1] - l[0]);
            if (w <= PRECISE_WIDTH) return Status.PRECISE;
            if (w <= CONFIRM_WIDTH) return Status.CONFIRMED;
        }
        return volleys.size() >= MAX_VOLLEYS ? Status.CAPPED : Status.SEARCHING;
    }

    /** Accepted for a model knot: both edges bracketed within CONFIRM_WIDTH and no contradictions. */
    public boolean accepted() {
        Status s = status();
        return s == Status.CONFIRMED || s == Status.PRECISE;
    }

    /** Suggested speed for the next volley; NaN when no further volley is useful (PRECISE or capped). */
    public double nextSpeed() {
        Status st = status();
        if (st == Status.PRECISE || volleys.size() >= MAX_VOLLEYS) return Double.NaN;
        if (volleys.isEmpty()) return prior;
        Volley last = volleys.get(volleys.size() - 1);
        if (st == Status.NOISY || last.outcome() == Outcome.INCOMPLETE) {
            // Repeat the most recent speed once; a second contradiction leaves the station NOISY for review.
            int same = 0;
            for (Volley v : volleys) if (v.speed == last.speed) same++;
            if (same < 2) return last.speed;
            if (st == Status.NOISY) return Double.NaN;
        }
        List<Double> in = speeds(Outcome.IN), sh = speeds(Outcome.SHORT), lg = speeds(Outcome.LONG);
        if (in.isEmpty()) {
            if (!sh.isEmpty() && !lg.isEmpty()) return round((sh.get(sh.size() - 1) + lg.get(0)) / 2);
            // Prior missed: step 30, then 60 after a second miss on the same side (a range is >= ~50 wide,
            // so jumping past it just produces the opposite miss, which is then bisected).
            if (!sh.isEmpty()) return round(sh.get(sh.size() - 1) + (sh.size() >= 2 ? 2 * STEP : STEP));
            if (!lg.isEmpty()) return round(lg.get(0) - (lg.size() >= 2 ? 2 * STEP : STEP));
            return last.speed;   // only incomplete volleys
        }
        double[] s = shortEdge(), l = longEdge();
        if (s == null) return round(in.get(0) - STEP);
        if (l == null) return round(in.get(in.size() - 1) + STEP);
        double ws = s[1] - s[0], wl = l[1] - l[0];
        if (Math.max(ws, wl) <= PRECISE_WIDTH) return Double.NaN;
        return ws >= wl ? round((s[0] + s[1]) / 2) : round((l[0] + l[1]) / 2);
    }

    public String summary() {
        double[] s = shortEdge(), l = longEdge();
        return String.format(Locale.US, "%s %d volleys | short edge %s | long edge %s | center %s",
                status(), volleys.size(), edge(s), edge(l),
                Double.isFinite(center()) ? String.format(Locale.US, "%.0f +/-%.0f", center(), uncertainty()) : "--");
    }

    private static String edge(double[] e) {
        return e == null ? "open" : String.format(Locale.US, "%.0f-%.0f", e[0], e[1]);
    }

    static double round(double v) { return Math.round(v / ROUND) * ROUND; }
}
