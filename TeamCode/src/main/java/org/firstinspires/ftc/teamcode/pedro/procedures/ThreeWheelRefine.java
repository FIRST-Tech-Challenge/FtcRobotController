package org.firstinspires.ftc.teamcode.pedro.procedures;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Refine an existing calibration from closed loops (user, Nov 27 2026; the idea is the UMBmark method):
 *   Loop 1: forward ~48, turn ~180, forward back, turn ~180, repeated, ending on the start mark facing the same way.
 *   Loop 3: forward ~48, turn ~90, strafe back to the start, turn back ~90, ending on the start mark.
 *   Scale:  forward/back between two marks a measured distance apart, clicking on each mark (absolute scale).
 * Only the start mark has to be exact in loops 1 and 3. The robot records raw pod counts the whole time; this class
 * replays them through Pedro's three-wheel math and finds the settings that bring every loop back to the start.
 */
final class ThreeWheelRefine {
    private ThreeWheelRefine() {}

    /** Pedro three-wheel settings in inches; directions are applied to the counts before replay. */
    static final class Params {
        double forwardInPerTick, strafeInPerTick, leftPodY, rightPodY, strafePodX, turnRadPerTick;

        Params(double f, double s, double ly, double ry, double sx) { this(f, s, ly, ry, sx, f); }

        Params(double f, double s, double ly, double ry, double sx, double turn) {
            forwardInPerTick = f; strafeInPerTick = s; leftPodY = ly; rightPodY = ry; strafePodX = sx; turnRadPerTick = turn;
        }

        Params copy() { return new Params(forwardInPerTick, strafeInPerTick, leftPodY, rightPodY, strafePodX, turnRadPerTick); }
    }

    /** Final pose of a recording: x, y in inches, heading in radians (unwrapped). */
    static double[] replay(List<long[]> samples, double[] dirs, Params p) {
        double x = 0, y = 0, th = 0;
        double spacing = p.leftPodY - p.rightPodY;
        long[] prev = samples.isEmpty() ? new long[3] : samples.get(0);
        for (long[] s : samples) {
            double dL = (s[0] - prev[0]) * dirs[0], dR = (s[1] - prev[1]) * dirs[1], dS = (s[2] - prev[2]) * dirs[2];
            prev = s;
            // Pedro ThreeWheelLocalizer.update (revhub 3.0.1)
            double dTh = p.turnRadPerTick * (dR - dL) / spacing;
            double dx = p.forwardInPerTick * (dR * p.leftPodY - dL * p.rightPodY) / spacing;
            double dy = p.strafeInPerTick * (dS - p.strafePodX * (dR - dL) / spacing);
            double mid = th + dTh / 2;
            x += dx * Math.cos(mid) - dy * Math.sin(mid);
            y += dx * Math.sin(mid) + dy * Math.cos(mid);
            th += dTh;
        }
        return new double[]{x, y, th};
    }

    /** How far a loop missed the start, with heading as the distance error it causes 48 in away. */
    static double[] closure(List<long[]> samples, double[] dirs, Params p) {
        double[] e = replay(samples, dirs, p);
        double turns = Math.rint(e[2] / (2 * Math.PI));
        return new double[]{e[0], e[1], (e[2] - turns * 2 * Math.PI) * 48};
    }

    /** Absolute forward scale from the fixed-leg legs: average of both forward pods, all legs. */
    static double ticksPerInchFromLegs(List<long[]> legs, double[] dirs, double distance) {
        double sum = 0;
        for (long[] leg : legs) sum += Math.abs((leg[0] * dirs[0] + leg[1] * dirs[1]) / 2.0);
        return sum / (legs.size() * distance);
    }

    static final class Result {
        Params refined;
        final List<String> lines = new ArrayList<>();
    }

    /**
     * Solves for what closed loops can measure: the pod spacing (heading) and the strafe/forward scale ratio, holding
     * the forward scale (from the Scale legs) and the pod center and strafe pod X (from the tape). A wrong pod
     * position only makes Pedro track a slightly different point on the robot; a loop that ends where it started,
     * facing the same way, brings that point back too, so loops can't see it. The tape is the source for those.
     */
    static Result solve(List<List<long[]>> loops, List<String> names, double[] dirs, Params start,
                        double tapeLeftY, double tapeRightY, double tapeStrafeX) {
        Result r = new Result();
        double center = (tapeLeftY + tapeRightY) / 2, tapeSpacing = tapeLeftY - tapeRightY;
        Params base = new Params(start.forwardInPerTick, start.strafeInPerTick, start.leftPodY, start.rightPodY, tapeStrafeX);
        double[] q = {start.leftPodY - start.rightPodY, start.strafeInPerTick / start.forwardInPerTick};
        for (int iter = 0; iter < 30; iter++) {
            double[] res = residuals(loops, dirs, base, center, q, tapeSpacing);
            double[][] jac = new double[res.length][2];
            for (int k = 0; k < 2; k++) {
                double[] qq = q.clone();
                double h = k == 0 ? 1e-4 : 1e-6;
                qq[k] += h;
                double[] r2 = residuals(loops, dirs, base, center, qq, tapeSpacing);
                for (int i = 0; i < res.length; i++) jac[i][k] = (r2[i] - res[i]) / h;
            }
            double[] step = leastSquares(jac, res);
            if (step == null) break;
            q[0] -= step[0];
            q[1] -= step[1];
            if (Math.abs(step[0]) < 1e-7 && Math.abs(step[1]) < 1e-10) break;
        }
        r.refined = toParams(base, center, q);
        for (int i = 0; i < loops.size(); i++) {
            double[] before = closure(loops.get(i), dirs, start), after = closure(loops.get(i), dirs, r.refined);
            r.lines.add(String.format(Locale.ROOT, "%s: missed the start by %.2f in, %.1f° before → %.2f in, %.1f° after",
                    names.get(i), Math.hypot(before[0], before[1]), Math.toDegrees(before[2] / 48),
                    Math.hypot(after[0], after[1]), Math.toDegrees(after[2] / 48)));
        }
        return r;
    }

    private static Params toParams(Params base, double center, double[] q) {
        return new Params(base.forwardInPerTick, base.forwardInPerTick * q[1], center + q[0] / 2, center - q[0] / 2, base.strafePodX, base.turnRadPerTick);
    }

    private static double[] residuals(List<List<long[]>> loops, double[] dirs, Params base, double center, double[] q, double tapeSpacing) {
        Params p = toParams(base, center, q);
        double[] out = new double[loops.size() * 3 + 2];
        int i = 0;
        for (List<long[]> loop : loops) for (double v : closure(loop, dirs, p)) out[i++] = v;
        out[i++] = 0.02 * (q[0] - tapeSpacing);   // weak pull toward the tape spacing
        out[i] = 0.2 * (q[1] - 1.0);              // weak pull: strafe and forward pods are the same wheels
        return out;
    }

    /** Solves (J^T J) x = J^T r; null if singular. */
    private static double[] leastSquares(double[][] j, double[] r) {
        int n = j[0].length;
        double[][] a = new double[n][n + 1];
        for (int row = 0; row < j.length; row++) {
            for (int c = 0; c < n; c++) {
                for (int d = 0; d < n; d++) a[c][d] += j[row][c] * j[row][d];
                a[c][n] += j[row][c] * r[row];
            }
        }
        for (int c = 0; c < n; c++) {
            int piv = c;
            for (int k = c + 1; k < n; k++) if (Math.abs(a[k][c]) > Math.abs(a[piv][c])) piv = k;
            if (Math.abs(a[piv][c]) < 1e-15) return null;
            double[] t = a[c]; a[c] = a[piv]; a[piv] = t;
            for (int k = 0; k < n; k++) {
                if (k == c) continue;
                double m = a[k][c] / a[c][c];
                for (int d = c; d <= n; d++) a[k][d] -= m * a[c][d];
            }
        }
        double[] x = new double[n];
        for (int c = 0; c < n; c++) x[c] = a[c][n] / a[c][c];
        return x;
    }
}
