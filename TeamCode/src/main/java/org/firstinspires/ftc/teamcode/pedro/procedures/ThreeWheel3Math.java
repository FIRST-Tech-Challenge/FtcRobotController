package org.firstinspires.ftc.teamcode.pedro.procedures;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The 3-step tuner's arithmetic (user, Nov 27 2026). Each measurement feeds the next instead of standing alone:
 *   1. Forward out-and-back: both parallel pods, both legs -> forward ticks/in per pod and encoder directions.
 *   2. Strafe out-and-back -> strafe ticks/in and direction, checked against the forward pods (same wheels).
 *   3. N counterclockwise turns -> pod spacing and strafe pod position, using the ticks/in from 1 and 2.
 * Your tape measurements set where the robot's center is and check everything; the spin sets the spacing,
 * which is what Pedro's heading depends on. All counts are raw ticks with the motor direction applied.
 */
final class ThreeWheel3Math {
    private ThreeWheel3Math() {}

    /** One pod's counts on the way out (a) and on the way back (b). */
    static final class Legs {
        final long[] out;   // L, R, S
        final long[] back;  // L, R, S
        Legs(long[] out, long[] back) { this.out = out; this.back = back; }
    }

    static final class Push {
        double leftTicksPerInch, rightTicksPerInch, strafeTicksPerInch;
        double leftDirection, rightDirection, strafeDirection;   // +1 FORWARD, -1 REVERSE (Pedro's Encoder values)
        double leftReturnInches, rightReturnInches, strafeReturnInches;
        final List<String> checks = new ArrayList<>();
    }

    /**
     * Forward out-and-back. directionSign = +1 if the user moved forward first, -1 if backward first.
     * ticks/in = (|out| + |back|) / (2 * distance), so a short or long push on one leg is averaged out.
     */
    static Push forward(Legs legs, double distance, int directionSign) {
        Push p = new Push();
        p.leftTicksPerInch = (Math.abs(legs.out[0]) + Math.abs(legs.back[0])) / (2.0 * distance);
        p.rightTicksPerInch = (Math.abs(legs.out[1]) + Math.abs(legs.back[1])) / (2.0 * distance);
        p.leftDirection = Math.signum(legs.out[0]) * directionSign >= 0 ? 1 : -1;
        p.rightDirection = Math.signum(legs.out[1]) * directionSign >= 0 ? 1 : -1;
        p.leftReturnInches = (legs.out[0] + legs.back[0]) / p.leftTicksPerInch;
        p.rightReturnInches = (legs.out[1] + legs.back[1]) / p.rightTicksPerInch;
        double agree = percent(p.leftTicksPerInch, p.rightTicksPerInch);
        p.checks.add(String.format(Locale.ROOT, "Left and right pods agree within %.2f%% (%.1f vs %.1f ticks/in)",
                agree, p.leftTicksPerInch, p.rightTicksPerInch));
        p.checks.add(String.format(Locale.ROOT, "Back at start: left pod %+.2f in, right pod %+.2f in from where it began",
                p.leftReturnInches, p.rightReturnInches));
        double legDiff = percent(Math.abs(legs.out[0]) + Math.abs(legs.out[1]), Math.abs(legs.back[0]) + Math.abs(legs.back[1]));
        p.checks.add(String.format(Locale.ROOT, "Out and back legs differ by %.2f%% (that's your push length, averaged out)", legDiff));
        double strafeIn = Math.abs(legs.out[2]) / Math.max(1e-9, (p.leftTicksPerInch + p.rightTicksPerInch) / 2);
        p.checks.add(String.format(Locale.ROOT, "Strafe pod moved %.2f in sideways on the way out (should be near 0)", strafeIn));
        return p;
    }

    /** Strafe out-and-back. directionSign = +1 if the user moved left first, -1 if right first. */
    static Push strafe(Legs legs, double distance, int directionSign, Push forward) {
        Push p = new Push();
        p.strafeTicksPerInch = (Math.abs(legs.out[2]) + Math.abs(legs.back[2])) / (2.0 * distance);
        p.strafeDirection = Math.signum(legs.out[2]) * directionSign >= 0 ? 1 : -1;
        p.strafeReturnInches = (legs.out[2] + legs.back[2]) / p.strafeTicksPerInch;
        p.checks.add(String.format(Locale.ROOT, "Back at start: strafe pod %+.2f in from where it began", p.strafeReturnInches));
        if (forward != null) {
            double fwd = (forward.leftTicksPerInch + forward.rightTicksPerInch) / 2;
            p.checks.add(String.format(Locale.ROOT, "Strafe pod vs forward pods (same wheels): %.1f vs %.1f ticks/in, %.2f%% apart",
                    p.strafeTicksPerInch, fwd, percent(p.strafeTicksPerInch, fwd)));
            double l = legs.out[0] * forward.leftDirection / forward.leftTicksPerInch;
            double r = legs.out[1] * forward.rightDirection / forward.rightTicksPerInch;
            p.checks.add(String.format(Locale.ROOT, "Forward pods moved %+.2f / %+.2f in while you strafed (should be near 0)", l, r));
        }
        return p;
    }

    /**
     * Forward between two measured lines, several round trips, clicking on each line (user, Nov 27). Only where the
     * robot sits at each click counts, so sliding on the way doesn't matter; more legs average out how well each
     * line was hit. directionSign = +1 if the first leg went forward, -1 if backward.
     */
    static Push forwardMarks(List<long[]> legs, double distance, int directionSign) {
        Push p = new Push();
        double sl = 0, sr = 0, netL = 0, netR = 0, maxSide = 0;
        for (long[] g : legs) { sl += Math.abs(g[0]); sr += Math.abs(g[1]); netL += g[0]; netR += g[1]; }
        int n = legs.size();
        p.leftTicksPerInch = sl / (n * distance);
        p.rightTicksPerInch = sr / (n * distance);
        p.leftDirection = Math.signum(legs.get(0)[0]) * directionSign >= 0 ? 1 : -1;
        p.rightDirection = Math.signum(legs.get(0)[1]) * directionSign >= 0 ? 1 : -1;
        double tpi = (p.leftTicksPerInch + p.rightTicksPerInch) / 2;
        p.leftReturnInches = netL / p.leftTicksPerInch;
        p.rightReturnInches = netR / p.rightTicksPerInch;
        double lo = Double.MAX_VALUE, hi = 0;
        StringBuilder each = new StringBuilder();
        for (long[] g : legs) {
            double len = (Math.abs(g[0]) + Math.abs(g[1])) / 2.0 / tpi;
            lo = Math.min(lo, len); hi = Math.max(hi, len);
            each.append(String.format(Locale.ROOT, each.length() == 0 ? "%.2f" : " · %.2f", len));
            maxSide = Math.max(maxSide, Math.abs(g[2]) / tpi);
        }
        p.checks.add(String.format(Locale.ROOT, "%d legs of %s in: %s in at this scale (spread %.2f in)", n, fmt(distance), each, hi - lo));
        p.checks.add(String.format(Locale.ROOT, "Left and right pods agree within %.2f%% (%.1f vs %.1f ticks/in)",
                percent(p.leftTicksPerInch, p.rightTicksPerInch), p.leftTicksPerInch, p.rightTicksPerInch));
        if (n % 2 == 0) p.checks.add(String.format(Locale.ROOT, "Back on the start line: left %+.2f in, right %+.2f in", p.leftReturnInches, p.rightReturnInches));
        p.checks.add(String.format(Locale.ROOT, "Strafe pod moved at most %.2f in sideways on any leg (should be near 0)", maxSide));
        return p;
    }

    /** Strafe between the same two lines, sideways. directionSign = +1 if the first leg went left. */
    static Push strafeMarks(List<long[]> legs, double distance, int directionSign, Push forward) {
        Push p = new Push();
        double ss = 0, net = 0, lo = Double.MAX_VALUE, hi = 0;
        for (long[] g : legs) { ss += Math.abs(g[2]); net += g[2]; }
        int n = legs.size();
        p.strafeTicksPerInch = ss / (n * distance);
        p.strafeDirection = Math.signum(legs.get(0)[2]) * directionSign >= 0 ? 1 : -1;
        p.strafeReturnInches = net / p.strafeTicksPerInch;
        for (long[] g : legs) { double len = Math.abs(g[2]) / p.strafeTicksPerInch; lo = Math.min(lo, len); hi = Math.max(hi, len); }
        p.checks.add(String.format(Locale.ROOT, "%d legs of %s in, spread %.2f in", n, fmt(distance), hi - lo));
        if (n % 2 == 0) p.checks.add(String.format(Locale.ROOT, "Back on the start line: strafe pod %+.2f in", p.strafeReturnInches));
        if (forward != null) {
            double fwd = (forward.leftTicksPerInch + forward.rightTicksPerInch) / 2;
            p.checks.add(String.format(Locale.ROOT, "Strafe pod vs forward pods (same wheels): %.1f vs %.1f ticks/in, %.2f%% apart",
                    p.strafeTicksPerInch, fwd, percent(p.strafeTicksPerInch, fwd)));
            double worst = 0;
            for (long[] g : legs) worst = Math.max(worst, Math.abs((g[0] * forward.leftDirection + g[1] * forward.rightDirection) / 2.0) / fwd);
            p.checks.add(String.format(Locale.ROOT, "Forward pods moved at most %.2f in on any strafe leg (should be near 0)", worst));
        }
        return p;
    }

    static final class Turn {
        double turns;
        double leftPodYSpin, rightPodYSpin, strafePodXSpin, spacingSpin;
        double leftPodY, rightPodY, strafePodX;          // the values to give Pedro
        double headingWithTapeDegrees;
        final List<String> checks = new ArrayList<>();
    }

    /**
     * N counterclockwise turns. Each pod rolls (turn angle) x (its distance from the pivot):
     *   parallel pods: forward travel = -theta * podY   ->  podY = -travel / theta
     *   strafe pod:    sideways travel = theta * podX   ->  podX =  travel / theta
     * The spacing (left minus right) doesn't depend on where you pivoted, so it comes from the spin.
     * Where the center sits does depend on the pivot, so it comes from your tape (midpoint of tapeLeft/tapeRight).
     */
    static Turn turn(long[] counts, double turns, Push forward, Push strafe,
                     double tapeLeftY, double tapeRightY, double tapeStrafeX) {
        Turn t = new Turn();
        t.turns = turns;
        double theta = 2 * Math.PI * turns;
        double inL = counts[0] * forward.leftDirection / forward.leftTicksPerInch;
        double inR = counts[1] * forward.rightDirection / forward.rightTicksPerInch;
        double inS = counts[2] * strafe.strafeDirection / strafe.strafeTicksPerInch;
        t.leftPodYSpin = -inL / theta;
        t.rightPodYSpin = -inR / theta;
        t.strafePodXSpin = inS / theta;
        t.spacingSpin = t.leftPodYSpin - t.rightPodYSpin;
        double tapeSpacing = tapeLeftY - tapeRightY;
        double mid = (tapeLeftY + tapeRightY) / 2;
        t.leftPodY = mid + t.spacingSpin / 2;
        t.rightPodY = mid - t.spacingSpin / 2;
        t.strafePodX = tapeStrafeX;
        t.headingWithTapeDegrees = Math.toDegrees((inR - inL) / tapeSpacing);
        double expected = 360.0 * turns;
        t.checks.add(String.format(Locale.ROOT, "Pod spacing: spin %.2f in, your tape %.2f in (%.2f%% apart)",
                t.spacingSpin, tapeSpacing, percent(t.spacingSpin, tapeSpacing)));
        t.checks.add(String.format(Locale.ROOT, "With your tape spacing the spin reads %.1f° for %s turn%s (%.0f°): %s",
                t.headingWithTapeDegrees, fmt(turns), turns == 1 ? "" : "s", expected,
                Math.abs(t.headingWithTapeDegrees - expected) <= 0.1 * expected ? "turn count looks right"
                        : "check the number of turns you made"));
        t.checks.add(String.format(Locale.ROOT, "Pivot: the spin puts the left/right pods at %+.2f / %+.2f in from where you turned; your tape says %+.2f / %+.2f from center",
                t.leftPodYSpin, t.rightPodYSpin, tapeLeftY, tapeRightY));
        t.checks.add(String.format(Locale.ROOT, "Strafe pod: spin %+.2f in, your tape %+.2f in (Pedro gets your tape value; the spin is shifted by wherever you pivoted)",
                t.strafePodXSpin, tapeStrafeX));
        return t;
    }

    static double percent(double a, double b) {
        double m = (Math.abs(a) + Math.abs(b)) / 2;
        return m == 0 ? 0 : Math.abs(a - b) / m * 100;
    }

    private static String fmt(double v) {
        return v == Math.rint(v) ? String.valueOf((long) v) : String.format(Locale.ROOT, "%.2f", v);
    }
}
