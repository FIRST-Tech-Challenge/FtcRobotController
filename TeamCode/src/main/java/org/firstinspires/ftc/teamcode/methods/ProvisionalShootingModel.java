package org.firstinspires.ftc.teamcode.methods;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * EXPERIMENTAL, UNVALIDATED model built from the 11 Dec 11 close-side waypoints (ShootingWaypoints.CLOSE). SDK-free.
 *
 * Same geometric aim and piecewise-linear speed architecture as the calibrated model. The knots are a quadratic
 * least-squares fit of the waypoint speeds against pivot-to-cell distance, sampled at five evenly spaced
 * distances across the waypoints' own distance range (37.6-77.7 in); speeds beyond that range (plus
 * EXTRAPOLATION_IN) are refused, never guessed. Waypoint speeds are "a speed that scored", not range centers.
 *
 * This model is never written to the model files, never offered to MainTeleOp, and ShootingModelStore refuses
 * to promote anything marked provisional. It is used only by the EXPERIMENT mode of Shooting | Pose Model
 * Calibration, whose results go to experiment.csv.
 */
public final class ProvisionalShootingModel {
    private ProvisionalShootingModel() { }

    public static final String STATUS = "PROVISIONAL";
    public static final int KNOTS = 5;
    public static final double EXTRAPOLATION_IN = 2;

    /** Pivot distance of each waypoint under the initial geometry. */
    public static double[] waypointDistances() {
        ShootingModel g = ShootingModel.initialGeometry();
        List<ShootingWaypoints.Point> pts = ShootingWaypoints.CLOSE;
        double[] d = new double[pts.size()];
        for (int i = 0; i < d.length; i++) d[i] = g.aim(pts.get(i).x, pts.get(i).y, pts.get(i).headingDeg).distance;
        return d;
    }

    public static double[] waypointSpeeds() {
        List<ShootingWaypoints.Point> pts = ShootingWaypoints.CLOSE;
        double[] v = new double[pts.size()];
        for (int i = 0; i < v.length; i++) v[i] = pts.get(i).velocityTicksPerSecond;
        return v;
    }

    /** Quadratic least squares v = c0 + c1 d + c2 d^2 over the points not excluded (exclude < 0: none). */
    static double[] quadratic(double[] d, double[] v, int exclude) {
        double[][] a = new double[3][4];
        for (int i = 0; i < d.length; i++) {
            if (i == exclude) continue;
            double[] row = {1, d[i], d[i] * d[i]};
            for (int r = 0; r < 3; r++) {
                for (int c = 0; c < 3; c++) a[r][c] += row[r] * row[c];
                a[r][3] += row[r] * v[i];
            }
        }
        for (int p = 0; p < 3; p++) {   // Gauss-Jordan with partial pivoting
            int best = p;
            for (int r = p + 1; r < 3; r++) if (Math.abs(a[r][p]) > Math.abs(a[best][p])) best = r;
            double[] t = a[p]; a[p] = a[best]; a[best] = t;
            for (int r = 0; r < 3; r++) {
                if (r == p) continue;
                double f = a[r][p] / a[p][p];
                for (int c = p; c < 4; c++) a[r][c] -= f * a[p][c];
            }
        }
        return new double[]{a[0][3] / a[0][0], a[1][3] / a[1][1], a[2][3] / a[2][2]};
    }

    static double eval(double[] c, double d) { return c[0] + c[1] * d + c[2] * d * d; }

    /** Leave-one-out prediction error at each waypoint (predicted - recorded), ticks/s. */
    public static double[] leaveOneOutErrors() {
        double[] d = waypointDistances(), v = waypointSpeeds(), e = new double[d.length];
        for (int i = 0; i < d.length; i++) e[i] = eval(quadratic(d, v, i), d[i]) - v[i];
        return e;
    }

    public static double rms(double[] e) {
        double s = 0;
        for (double x : e) s += x * x;
        return Math.sqrt(s / e.length);
    }

    public static ShootingModel build() {
        double[] d = waypointDistances(), v = waypointSpeeds(), c = quadratic(d, v, -1);
        double lo = Double.POSITIVE_INFINITY, hi = Double.NEGATIVE_INFINITY;
        for (double x : d) { lo = Math.min(lo, x); hi = Math.max(hi, x); }
        double u = rms(leaveOneOutErrors());
        double[] kd = new double[KNOTS], ks = new double[KNOTS], ku = new double[KNOTS];
        for (int i = 0; i < KNOTS; i++) {
            kd[i] = Math.round((lo + i * (hi - lo) / (KNOTS - 1)) * 10) / 10.0;
            ks[i] = Math.round(eval(c, kd[i]));
            ku[i] = Math.round(u);
        }
        ShootingModel g = ShootingModel.initialGeometry();
        return new ShootingModel(g.targetX, g.targetY, g.pivotForward, g.pivotLeft, g.turretCorrectionDeg,
                kd, ks, ku, ShootingModel.INITIAL_REGION, g.marginIn, EXTRAPOLATION_IN);
    }

    public static Map<String, String> meta() {
        Map<String, String> m = new LinkedHashMap<>();
        m.put("status", STATUS);
        m.put("provisional", "true");
        m.put("model.version", "0");
        m.put("source", "quadratic fit of 11 Dec 11 waypoint speeds; UNVALIDATED, experiment only");
        return m;
    }

    /** As a Loaded (status PROVISIONAL: validated() is always false). */
    public static ShootingModelStore.Loaded loaded() {
        return ShootingModelStore.parse(ShootingModelStore.serialize(build(), meta()), "provisional (compiled, Dec 11 waypoints)");
    }

    /** Offline evaluation: fit quality, aim residuals and predictions at the uncalibrated validation spots. */
    public static String report() {
        ShootingModel m = build();
        StringBuilder b = new StringBuilder();
        b.append("PROVISIONAL MODEL (UNVALIDATED) ").append(m.fingerprint()).append('\n');
        b.append("Knots (pivot in -> ticks/s):");
        for (int i = 0; i < m.knotCount(); i++) b.append(String.format(Locale.US, " %.1f->%.0f", m.knotDistance(i), m.knotSpeed(i)));
        b.append(String.format(Locale.US, "%nSpeeds served for %.1f-%.1f in; refused outside.%n",
                m.knotDistance(0) - EXTRAPOLATION_IN, m.knotDistance(m.knotCount() - 1) + EXTRAPOLATION_IN));
        b.append("Waypoint  dist  recorded  model  LOO-err | turret rec  geo  diff  lateral@cell\n");
        double[] d = waypointDistances(), loo = leaveOneOutErrors();
        for (int i = 0; i < d.length; i++) {
            ShootingWaypoints.Point p = ShootingWaypoints.CLOSE.get(i);
            ShootingModel.Solution s = m.evaluate(p.x, p.y, p.headingDeg);
            double diff = ShootingModel.wrapDeg(s.turretDeg - p.turretDeg);
            b.append(String.format(Locale.US, "WP%-3d %6.1f %8d %7.0f %+7.0f | %9.1f %5.1f %+5.1f %+6.1f in%n",
                    p.id, d[i], p.velocityTicksPerSecond, s.speed, loo[i], p.turretDeg, s.turretDeg, diff,
                    Math.toRadians(diff) * d[i]));
        }
        b.append(String.format(Locale.US, "Leave-one-out speed error: RMS %.0f, max %.0f ticks/s%n", rms(loo), maxAbs(loo)));
        b.append("Uncalibrated spots (heading 90):\n");
        for (ShootingValidation.Spot sp : ShootingValidation.SPOTS) {
            ShootingModel.Solution s = m.evaluate(sp.x, sp.y, 90);
            b.append(String.format(Locale.US, "%-4s (%5.1f,%5.1f) d=%5.1f turret=%6.1f %s%n", sp.id, sp.x, sp.y,
                    s.distance, s.turretDeg, s.ok() ? String.format(Locale.US, "speed %.0f", s.speed) : s.status.toString()));
        }
        b.append("Model problems (why it cannot be a competition model): ").append(m.problems()).append('\n');
        return b.toString();
    }

    private static double maxAbs(double[] e) {
        double x = 0;
        for (double v : e) x = Math.max(x, Math.abs(v));
        return x;
    }
}
