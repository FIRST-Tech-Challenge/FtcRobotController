package org.firstinspires.ftc.teamcode.methods;

import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Pose-based shooting model for the red scoring cell (AprilTags 30-33). SDK-free and immutable.
 *
 * Turret angle is geometric: aim from the turret pivot at the cell center, relative to the chassis,
 * positive LEFT/counterclockwise (the recorded-waypoint convention). Flywheel speed is piecewise-linear
 * in pivot-to-cell distance through calibrated scoring-range centers ("knots").
 *
 * Field frame: inches, origin at the bottom-left field corner, heading counterclockwise from +X
 * (the Pinpoint/Pedro pose used by MainTeleOp and ShootingWaypoints).
 */
public final class ShootingModel {
    public enum Status { OK, OUT_OF_REGION, EXTRAPOLATION, UNREACHABLE, INVALID_POSE }

    /** Largest turret target magnitude accepted. Software travel limits are +/-180. */
    public static final double REACH_LIMIT_DEG = 170;
    /** Knot spacing limits: piecewise-linear error grows with the square of spacing. */
    public static final double MIN_KNOT_GAP_IN = 4, MAX_KNOT_GAP_IN = 20;
    /** Plausible flywheel targets (ticks/s); outside this range a knot is treated as corrupt. */
    public static final double MIN_SPEED = 1200, MAX_SPEED = 1900;
    public static final int MIN_KNOTS = 3;
    /**
     * Steepest allowed speed change between neighboring knots, ticks/s per inch. Speed may fall with distance:
     * with a fixed launch angle the ball must still climb to the cell at short range, and the Dec 11 bank shows
     * 37.6 in needing more than 42-48 in. The steepest stretch of that bank is about 8/in (64-78 in).
     */
    public static final double MAX_SLOPE_PER_IN = 15;

    // ---------- Initial geometry (not a speed model) ----------
    /** Cell-center estimate from the Dec 11 waypoint bank; to be confirmed by validation. */
    public static final double INITIAL_TARGET_X = 63.6, INITIAL_TARGET_Y = 54.7;
    /** Turret pivot relative to the robot pose origin: 2.25 in behind center (doc/coordinate-aim-offsets.md). */
    public static final double INITIAL_PIVOT_FORWARD = -2.25, INITIAL_PIVOT_LEFT = 0;
    public static final double INITIAL_MARGIN_IN = 4;
    /** Convex hull of the Dec 11 shooting waypoints (ShootingWaypoints IDs 6, 5, 11, 4, 8, 7). */
    public static final double[][] INITIAL_REGION = {
            {16.223354790154406, 20.0310474305641}, {36.49427759365773, 17.463342861866387},
            {107.9812742218258, 10.354490505428766}, {128.56220395546262, 14.20625701664001},
            {38.26938178595596, 25.86903970072589}, {16.781885342335137, 27.62584536094365}};

    public final double targetX, targetY, pivotForward, pivotLeft, turretCorrectionDeg;
    public final double marginIn, extrapolationIn;
    private final double[] knotDistance, knotSpeed, knotUncertainty;
    private final double[][] region;

    public ShootingModel(double targetX, double targetY, double pivotForward, double pivotLeft,
                         double turretCorrectionDeg, double[] knotDistance, double[] knotSpeed,
                         double[] knotUncertainty, double[][] region, double marginIn, double extrapolationIn) {
        if (!finite(targetX, targetY, pivotForward, pivotLeft, turretCorrectionDeg, marginIn, extrapolationIn)
                || marginIn < 0 || marginIn > 24 || extrapolationIn < 0 || extrapolationIn > 12
                || Math.abs(pivotForward) > 12 || Math.abs(pivotLeft) > 12 || Math.abs(turretCorrectionDeg) > 15)
            throw new IllegalArgumentException("Invalid geometry, margin or extrapolation");
        if (knotDistance == null || knotSpeed == null || knotUncertainty == null
                || knotDistance.length != knotSpeed.length || knotDistance.length != knotUncertainty.length)
            throw new IllegalArgumentException("Knot arrays must have equal lengths");
        for (int i = 0; i < knotDistance.length; i++) {
            if (!finite(knotDistance[i], knotSpeed[i], knotUncertainty[i]) || knotDistance[i] <= 0
                    || knotUncertainty[i] < 0)
                throw new IllegalArgumentException("Knot " + (i + 1) + " is not finite/positive");
            if (i > 0 && knotDistance[i] <= knotDistance[i - 1])
                throw new IllegalArgumentException("Knot distances must strictly increase");
        }
        if (region == null || region.length < 3) throw new IllegalArgumentException("Region needs 3+ vertices");
        for (double[] v : region)
            if (v == null || v.length != 2 || !finite(v[0], v[1])) throw new IllegalArgumentException("Invalid region vertex");
        this.targetX = targetX; this.targetY = targetY;
        this.pivotForward = pivotForward; this.pivotLeft = pivotLeft;
        this.turretCorrectionDeg = turretCorrectionDeg;
        this.knotDistance = knotDistance.clone(); this.knotSpeed = knotSpeed.clone();
        this.knotUncertainty = knotUncertainty.clone();
        this.region = new double[region.length][];
        for (int i = 0; i < region.length; i++) this.region[i] = region[i].clone();
        this.marginIn = marginIn; this.extrapolationIn = extrapolationIn;
    }

    /** Geometry for calibration before any knots exist: aims, but never produces a speed. */
    public static ShootingModel initialGeometry() {
        return new ShootingModel(INITIAL_TARGET_X, INITIAL_TARGET_Y, INITIAL_PIVOT_FORWARD, INITIAL_PIVOT_LEFT, 0,
                new double[0], new double[0], new double[0], INITIAL_REGION, INITIAL_MARGIN_IN, 0);
    }

    /** Same geometry and region with new knots (calibration output). */
    public ShootingModel withKnots(double[] distance, double[] speed, double[] uncertainty) {
        return new ShootingModel(targetX, targetY, pivotForward, pivotLeft, turretCorrectionDeg,
                distance, speed, uncertainty, region, marginIn, extrapolationIn);
    }

    public ShootingModel withMargin(double margin) {
        return new ShootingModel(targetX, targetY, pivotForward, pivotLeft, turretCorrectionDeg,
                knotDistance, knotSpeed, knotUncertainty, region, margin, extrapolationIn);
    }

    public int knotCount() { return knotDistance.length; }
    public double knotDistance(int i) { return knotDistance[i]; }
    public double knotSpeed(int i) { return knotSpeed[i]; }
    public double knotUncertainty(int i) { return knotUncertainty[i]; }
    public int regionVertexCount() { return region.length; }
    public double regionX(int i) { return region[i][0]; }
    public double regionY(int i) { return region[i][1]; }

    // ---------- Evaluation ----------
    public static final class Solution {
        public final Status status;
        public final String reason;
        /** Pivot-to-cell distance (in), turret target (deg, + = left), flywheel target (ticks/s; NaN if none). */
        public final double distance, turretDeg, speed;
        Solution(Status status, String reason, double distance, double turretDeg, double speed) {
            this.status = status; this.reason = reason;
            this.distance = distance; this.turretDeg = turretDeg; this.speed = speed;
        }
        public boolean ok() { return status == Status.OK; }
    }

    /** Full shooting solution: region, knots and turret reach must all be satisfied. */
    public Solution evaluate(double x, double y, double headingDeg) {
        Solution aim = aim(x, y, headingDeg);
        if (aim.status == Status.INVALID_POSE) return aim;
        if (!inRegion(x, y))
            return new Solution(Status.OUT_OF_REGION, String.format(Locale.US,
                    "OUT OF REGION: (%.1f, %.1f) is not within %.0f in of the calibrated grid", x, y, marginIn),
                    aim.distance, aim.turretDeg, Double.NaN);
        double speed = speedAt(aim.distance);
        if (!Double.isFinite(speed))
            return new Solution(Status.EXTRAPOLATION, knotDistance.length == 0 ? "NO SPEED MODEL: no calibrated knots"
                    : String.format(Locale.US, "EXTRAPOLATION: %.1f in is outside calibrated %.1f-%.1f in",
                    aim.distance, knotDistance[0], knotDistance[knotDistance.length - 1]),
                    aim.distance, aim.turretDeg, Double.NaN);
        if (aim.status != Status.OK) return new Solution(aim.status, aim.reason, aim.distance, aim.turretDeg, speed);
        return new Solution(Status.OK, "OK", aim.distance, aim.turretDeg, speed);
    }

    /** Geometric aim only (calibration): ignores region and knots. Status OK, UNREACHABLE or INVALID_POSE. */
    public Solution aim(double x, double y, double headingDeg) {
        if (!finite(x, y, headingDeg))
            return new Solution(Status.INVALID_POSE, "INVALID POSE", Double.NaN, Double.NaN, Double.NaN);
        double h = Math.toRadians(headingDeg);
        double px = x + pivotForward * Math.cos(h) - pivotLeft * Math.sin(h);
        double py = y + pivotForward * Math.sin(h) + pivotLeft * Math.cos(h);
        double dx = targetX - px, dy = targetY - py, distance = Math.hypot(dx, dy);
        if (distance < 1) return new Solution(Status.INVALID_POSE, "Pivot is at the target", distance, Double.NaN, Double.NaN);
        double turret = wrapDeg(Math.toDegrees(Math.atan2(dy, dx)) - headingDeg + turretCorrectionDeg);
        if (Math.abs(turret) > REACH_LIMIT_DEG)
            return new Solution(Status.UNREACHABLE, String.format(Locale.US,
                    "UNREACHABLE: turret %.0f deg exceeds +/-%.0f; turn the chassis toward the hive", turret, REACH_LIMIT_DEG),
                    distance, turret, Double.NaN);
        return new Solution(Status.OK, "OK", distance, turret, Double.NaN);
    }

    /** Piecewise-linear speed; linear extension only within extrapolationIn of the end knots, else NaN. */
    public double speedAt(double distance) {
        int n = knotDistance.length;
        if (n < 2 || !Double.isFinite(distance)) return Double.NaN;
        if (distance < knotDistance[0] - extrapolationIn || distance > knotDistance[n - 1] + extrapolationIn)
            return Double.NaN;
        int i = 0;
        while (i < n - 2 && distance > knotDistance[i + 1]) i++;
        double t = (distance - knotDistance[i]) / (knotDistance[i + 1] - knotDistance[i]);
        return knotSpeed[i] + t * (knotSpeed[i + 1] - knotSpeed[i]);
    }

    /** Robot center inside the region polygon or within marginIn of its boundary. */
    public boolean inRegion(double x, double y) {
        if (!finite(x, y)) return false;
        if (insidePolygon(x, y)) return true;
        for (int i = 0; i < region.length; i++) {
            double[] a = region[i], b = region[(i + 1) % region.length];
            if (segmentDistance(x, y, a[0], a[1], b[0], b[1]) <= marginIn) return true;
        }
        return false;
    }

    /** Headings within this many degrees of facing the cell must never be EXTRAPOLATION inside the region. */
    public static final double COVERAGE_HEADING_TOLERANCE_DEG = 45;

    /**
     * Pivot-distance range the knots must cover: every robot-center position in the region, with the chassis
     * facing the cell within +/-COVERAGE_HEADING_TOLERANCE_DEG. Other headings at the extreme edges are
     * refused explicitly as EXTRAPOLATION, never clamped.
     */
    public double[] requiredDistanceRange() {
        double minX = Double.POSITIVE_INFINITY, maxX = Double.NEGATIVE_INFINITY;
        double minY = Double.POSITIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY;
        for (double[] v : region) {
            minX = Math.min(minX, v[0]); maxX = Math.max(maxX, v[0]);
            minY = Math.min(minY, v[1]); maxY = Math.max(maxY, v[1]);
        }
        double lo = Double.POSITIVE_INFINITY, hi = Double.NEGATIVE_INFINITY, step = .5;
        for (double x = minX - marginIn; x <= maxX + marginIn + 1e-9; x += step)
            for (double y = minY - marginIn; y <= maxY + marginIn + 1e-9; y += step) {
                if (!inRegion(x, y)) continue;
                double d = Math.hypot(targetX - x, targetY - y);
                lo = Math.min(lo, d); hi = Math.max(hi, d);
            }
        // Facing the cell, the pivot adds (-forward*cos(t) + left*sin(t)) to the center distance at offset t.
        double addLo = Double.POSITIVE_INFINITY, addHi = Double.NEGATIVE_INFINITY;
        for (double t = -COVERAGE_HEADING_TOLERANCE_DEG; t <= COVERAGE_HEADING_TOLERANCE_DEG + 1e-9; t += 1) {
            double r = Math.toRadians(t), add = -pivotForward * Math.cos(r) + pivotLeft * Math.sin(r);
            addLo = Math.min(addLo, add); addHi = Math.max(addHi, add);
        }
        return new double[]{lo + addLo, hi + addHi};
    }

    /** Every problem that makes this model unusable for competition shooting; empty when usable. */
    public List<String> problems() {
        List<String> out = new ArrayList<>();
        int n = knotDistance.length;
        if (n < MIN_KNOTS) out.add("Needs at least " + MIN_KNOTS + " knots, has " + n);
        for (int i = 0; i < n; i++) {
            if (knotSpeed[i] < MIN_SPEED || knotSpeed[i] > MAX_SPEED)
                out.add(String.format(Locale.US, "Knot %d speed %.0f outside %.0f-%.0f", i + 1, knotSpeed[i], MIN_SPEED, MAX_SPEED));
            if (i > 0) {
                double gap = knotDistance[i] - knotDistance[i - 1];
                if (gap < MIN_KNOT_GAP_IN || gap > MAX_KNOT_GAP_IN)
                    out.add(String.format(Locale.US, "Knots %d-%d are %.1f in apart (allowed %.0f-%.0f)",
                            i, i + 1, gap, MIN_KNOT_GAP_IN, MAX_KNOT_GAP_IN));
                double slope = gap > 0 ? (knotSpeed[i] - knotSpeed[i - 1]) / gap : Double.POSITIVE_INFINITY;
                if (Math.abs(slope) > MAX_SLOPE_PER_IN)
                    out.add(String.format(Locale.US, "Speed changes %.1f/in between knots %d and %d (limit %.0f/in)",
                            slope, i, i + 1, MAX_SLOPE_PER_IN));
            }
        }
        if (n >= 2) {
            double[] need = requiredDistanceRange();
            if (knotDistance[0] - extrapolationIn > need[0] + 1e-6)
                out.add(String.format(Locale.US, "Closest knot %.1f in does not cover region minimum %.1f in",
                        knotDistance[0], need[0]));
            if (knotDistance[n - 1] + extrapolationIn < need[1] - 1e-6)
                out.add(String.format(Locale.US, "Farthest knot %.1f in does not cover region maximum %.1f in",
                        knotDistance[n - 1], need[1]));
        }
        return out;
    }

    /**
     * Identifies every value that changes shooting behavior. Validation results are only valid for the
     * fingerprint they were collected with; any change produces a different fingerprint.
     */
    public String fingerprint() {
        return sha256(canonical()).substring(0, 16);
    }

    String canonical() {
        StringBuilder s = new StringBuilder("v1");
        s.append(String.format(Locale.US, "|t=%.6f,%.6f|p=%.6f,%.6f|c=%.6f|m=%.6f|e=%.6f",
                targetX, targetY, pivotForward, pivotLeft, turretCorrectionDeg, marginIn, extrapolationIn));
        s.append("|k=");
        for (int i = 0; i < knotDistance.length; i++)
            s.append(String.format(Locale.US, "%.6f:%.6f;", knotDistance[i], knotSpeed[i]));
        s.append("|r=");
        for (double[] v : region) s.append(String.format(Locale.US, "%.6f,%.6f;", v[0], v[1]));
        s.append(String.format(Locale.US, "|reach=%.3f", REACH_LIMIT_DEG));
        return s.toString();
    }

    @Override public boolean equals(Object o) {
        return o instanceof ShootingModel && ((ShootingModel) o).canonical().equals(canonical())
                && Arrays.equals(((ShootingModel) o).knotUncertainty, knotUncertainty);
    }
    @Override public int hashCode() { return canonical().hashCode(); }

    // ---------- Helpers ----------
    public static double wrapDeg(double degrees) {
        double r = Math.toRadians(degrees);
        return Math.toDegrees(Math.atan2(Math.sin(r), Math.cos(r)));
    }

    private boolean insidePolygon(double x, double y) {
        boolean inside = false;
        for (int i = 0, j = region.length - 1; i < region.length; j = i++) {
            double xi = region[i][0], yi = region[i][1], xj = region[j][0], yj = region[j][1];
            if ((yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) inside = !inside;
        }
        return inside;
    }

    private static double segmentDistance(double x, double y, double ax, double ay, double bx, double by) {
        double vx = bx - ax, vy = by - ay, len = vx * vx + vy * vy;
        double t = len == 0 ? 0 : Math.max(0, Math.min(1, ((x - ax) * vx + (y - ay) * vy) / len));
        return Math.hypot(x - (ax + t * vx), y - (ay + t * vy));
    }

    static boolean finite(double... values) {
        for (double v : values) if (!Double.isFinite(v)) return false;
        return true;
    }

    static String sha256(String text) {
        try {
            byte[] hash = MessageDigest.getInstance("SHA-256").digest(text.getBytes(StandardCharsets.UTF_8));
            StringBuilder hex = new StringBuilder();
            for (byte b : hash) hex.append(String.format(Locale.US, "%02x", b));
            return hex.toString();
        } catch (NoSuchAlgorithmException e) {
            throw new IllegalStateException("SHA-256 unavailable", e);
        }
    }
}
