package org.firstinspires.ftc.teamcode.methods;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Calibration stations, the observation log format, and knot building. SDK-free.
 *
 * Five stations span the region's required pivot-distance range: S1 at or inside the near end, S5 at or
 * beyond the far end, S2-S4 evenly between (about 13 in apart; the windows keep every gap under the 20 in knot limit, so no
 * station can be skipped). The observation log is append-only; a RESET line discards earlier volleys of one
 * station only, so a station can be recalibrated without touching the others.
 */
public final class ShootingCalibrationPlan {
    public static final String OBSERVATIONS = "observations.csv";
    public static final String HEADER =
            "utc_ms,session,kind,station,x,y,heading,distance,speed,hit,short,long,lateral,other,not_fired";
    public static final int STATIONS = 5;
    /** Acceptable distance window around an interior station's target distance. */
    public static final double INTERIOR_WINDOW_IN = 2.5;
    /** End stations: S1 may be up to this much closer than required, S5 this much farther. */
    public static final double END_WINDOW_IN = 4;
    /**
     * Starting speed estimate per station from the Dec 11 waypoint bank (each saved speed was "a speed that
     * scored", not a range center). Only used as the first test speed.
     */
    public static double oldDataPrior(double distance) {
        // Quadratic least-squares fit of the 11 Dec 11 waypoint speeds against pivot-to-cell distance
        // (37.6-77.7 in, residuals within 30 ticks/s). Only a starting guess; the estimator finds both edges.
        double v = 1847.75 - 16.3307 * distance + .182490 * distance * distance;
        return Math.max(ShootingModel.MIN_SPEED, Math.min(ShootingModel.MAX_SPEED, v));
    }

    private final ShootingModel geometry;
    private final double[] targetDistance, windowLo, windowHi;

    public ShootingCalibrationPlan(ShootingModel geometry) {
        this.geometry = geometry;
        double[] need = geometry.requiredDistanceRange();
        targetDistance = new double[STATIONS]; windowLo = new double[STATIONS]; windowHi = new double[STATIONS];
        double step = (need[1] - need[0]) / (STATIONS - 1);
        for (int i = 0; i < STATIONS; i++) {
            targetDistance[i] = need[0] + i * step;
            windowLo[i] = targetDistance[i] - INTERIOR_WINDOW_IN;
            windowHi[i] = targetDistance[i] + INTERIOR_WINDOW_IN;
        }
        windowLo[0] = need[0] - END_WINDOW_IN; windowHi[0] = need[0];
        targetDistance[0] = need[0] - END_WINDOW_IN / 2;
        windowLo[STATIONS - 1] = need[1]; windowHi[STATIONS - 1] = need[1] + END_WINDOW_IN;
        targetDistance[STATIONS - 1] = need[1] + END_WINDOW_IN / 2;
    }

    public ShootingModel geometry() { return geometry; }
    public double targetDistance(int station) { return targetDistance[station]; }
    public double windowLo(int station) { return windowLo[station]; }
    public double windowHi(int station) { return windowHi[station]; }
    public boolean inWindow(int station, double distance) {
        return Double.isFinite(distance) && distance >= windowLo[station] && distance <= windowHi[station];
    }
    public static String name(int station) { return "S" + (station + 1); }

    // ---------- Observation log ----------
    public static final class Observation {
        public final long utcMs; public final String session, kind; public final int station;
        public final double x, y, heading, distance, speed;
        public final int hit, shortBalls, longBalls, lateral, other, notFired;
        public Observation(long utcMs, String session, String kind, int station, double x, double y, double heading,
                           double distance, double speed, int hit, int shortBalls, int longBalls, int lateral,
                           int other, int notFired) {
            this.utcMs = utcMs; this.session = session; this.kind = kind; this.station = station;
            this.x = x; this.y = y; this.heading = heading; this.distance = distance; this.speed = speed;
            this.hit = hit; this.shortBalls = shortBalls; this.longBalls = longBalls;
            this.lateral = lateral; this.other = other; this.notFired = notFired;
        }
        public String csv() {
            return String.format(Locale.US, "%d,%s,%s,%d,%.3f,%.3f,%.3f,%.3f,%.1f,%d,%d,%d,%d,%d,%d",
                    utcMs, session, kind, station + 1, x, y, heading, distance, speed,
                    hit, shortBalls, longBalls, lateral, other, notFired);
        }
        public static Observation parse(String line) {
            String[] f = line.split(",");
            if (f.length != 15) throw new IllegalArgumentException("expected 15 fields");
            return new Observation(Long.parseLong(f[0]), f[1], f[2], Integer.parseInt(f[3]) - 1,
                    Double.parseDouble(f[4]), Double.parseDouble(f[5]), Double.parseDouble(f[6]),
                    Double.parseDouble(f[7]), Double.parseDouble(f[8]), Integer.parseInt(f[9]),
                    Integer.parseInt(f[10]), Integer.parseInt(f[11]), Integer.parseInt(f[12]),
                    Integer.parseInt(f[13]), Integer.parseInt(f[14]));
        }
        public ScoringRangeEstimator.Volley volley() {
            return new ScoringRangeEstimator.Volley(speed, hit, shortBalls, longBalls, lateral, other, notFired);
        }
    }

    public static Observation volley(long utcMs, String session, int station, double x, double y, double heading,
                                     double distance, double speed, int hit, int sh, int lg, int lateral, int other,
                                     int notFired) {
        return new Observation(utcMs, session, "VOLLEY", station, x, y, heading, distance, speed,
                hit, sh, lg, lateral, other, notFired);
    }

    public static Observation reset(long utcMs, String session, int station) {
        return new Observation(utcMs, session, "RESET", station, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                Double.NaN, 0, 0, 0, 0, 0, 0);
    }

    /** Removes the station's most recent saved volley (append-only log: the volley line stays for the record). */
    public static Observation undo(long utcMs, String session, int station) {
        return new Observation(utcMs, session, "UNDO", station, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                Double.NaN, 0, 0, 0, 0, 0, 0);
    }

    /** Current (non-superseded) volleys per station, in log order. Malformed lines are skipped and counted. */
    public static final class State {
        public final List<List<Observation>> stations = new ArrayList<>();
        public int skippedLines;
        State() { for (int i = 0; i < STATIONS; i++) stations.add(new ArrayList<>()); }
    }

    public static State replay(List<String> lines) {
        State s = new State();
        for (String line : lines) {
            if (line.isEmpty() || line.startsWith("utc_ms")) continue;
            Observation o;
            try { o = Observation.parse(line); } catch (RuntimeException e) { s.skippedLines++; continue; }
            if (o.station < 0 || o.station >= STATIONS) { s.skippedLines++; continue; }
            if ("RESET".equals(o.kind)) s.stations.get(o.station).clear();
            else if ("UNDO".equals(o.kind)) {
                List<Observation> v = s.stations.get(o.station);
                if (!v.isEmpty()) v.remove(v.size() - 1);
            }
            else if ("VOLLEY".equals(o.kind)) s.stations.get(o.station).add(o);
            else s.skippedLines++;
        }
        return s;
    }

    /** Estimator for one station: prior from accepted neighbors when available, else the old waypoint data. */
    public ScoringRangeEstimator estimator(State state, int station) {
        double prior = priorFor(state, station);
        ScoringRangeEstimator e = new ScoringRangeEstimator(prior);
        for (Observation o : state.stations.get(station)) e.add(o.volley());
        return e;
    }

    /**
     * Starting speed: the old-data curve's shape, shifted to pass through accepted stations (offset interpolated
     * between the stations on either side, or the nearest station's offset outside them). Straight lines between
     * stations are avoided because the curve bends. The plain old-data curve when none is accepted.
     */
    public double priorFor(State state, int station) {
        double d = targetDistance[station];
        double[] below = null, above = null, nearest = null;
        for (int i = 0; i < STATIONS; i++) {
            if (i == station) continue;
            ScoringRangeEstimator e = new ScoringRangeEstimator(oldDataPrior(targetDistance[i]));
            for (Observation o : state.stations.get(i)) e.add(o.volley());
            if (!e.accepted()) continue;
            double[] k = {meanDistance(state, i), e.center()};
            if (k[0] <= d && (below == null || k[0] > below[0])) below = k;
            if (k[0] >= d && (above == null || k[0] < above[0])) above = k;
            if (nearest == null || Math.abs(k[0] - d) < Math.abs(nearest[0] - d)) nearest = k;
        }
        double v;
        if (below != null && above != null && above[0] - below[0] > 1) {
            double ob = below[1] - oldDataPrior(below[0]), oa = above[1] - oldDataPrior(above[0]);
            v = oldDataPrior(d) + ob + (d - below[0]) * (oa - ob) / (above[0] - below[0]);
        }
        else if (nearest != null) v = oldDataPrior(d) + (nearest[1] - oldDataPrior(nearest[0]));
        else v = oldDataPrior(d);
        return Math.max(ShootingModel.MIN_SPEED, Math.min(ShootingModel.MAX_SPEED, v));
    }

    /** Mean pivot distance of a station's current volleys (the knot distance), or its target if none. */
    public double meanDistance(State state, int station) {
        double sum = 0; int n = 0;
        for (Observation o : state.stations.get(station)) if (Double.isFinite(o.distance)) { sum += o.distance; n++; }
        return n == 0 ? targetDistance[station] : sum / n;
    }

    /** Model from accepted stations only; null if fewer than two are accepted. Unaccepted stations are omitted. */
    public ShootingModel candidate(State state) {
        List<double[]> knots = new ArrayList<>();
        for (int i = 0; i < STATIONS; i++) {
            ScoringRangeEstimator e = estimator(state, i);
            if (e.accepted()) knots.add(new double[]{meanDistance(state, i), e.center(), e.uncertainty()});
        }
        if (knots.size() < 2) return null;
        knots.sort((p, q) -> Double.compare(p[0], q[0]));
        double[] d = new double[knots.size()], s = new double[knots.size()], u = new double[knots.size()];
        for (int i = 0; i < knots.size(); i++) { d[i] = knots.get(i)[0]; s[i] = knots.get(i)[1]; u[i] = knots.get(i)[2]; }
        try {
            return geometry.withKnots(d, s, u);
        } catch (IllegalArgumentException e) {
            return null;   // two stations at the same distance: operator must redo one
        }
    }

    /** Problems that block promotion from the calibration side (independent of validation). */
    public List<String> calibrationProblems(State state) {
        List<String> out = new ArrayList<>();
        for (int i = 0; i < STATIONS; i++) {
            ScoringRangeEstimator e = estimator(state, i);
            if (!e.accepted()) out.add(name(i) + " not confirmed (" + e.status() + ")");
            double d = meanDistance(state, i);
            if (!state.stations.get(i).isEmpty() && !inWindow(i, d))
                out.add(String.format(Locale.US, "%s mean distance %.1f outside %.1f-%.1f", name(i), d, windowLo[i], windowHi[i]));
        }
        ShootingModel m = candidate(state);
        if (m == null) out.add("No candidate model");
        else out.addAll(m.problems());
        return out;
    }

    /** Metadata describing the calibration behind a candidate. */
    public Map<String, String> candidateMeta(State state, String session) {
        Map<String, String> meta = new LinkedHashMap<>();
        meta.put("session", session);
        for (int i = 0; i < STATIONS; i++) meta.put("calibration." + name(i), estimator(state, i).summary());
        return meta;
    }
}
