package org.firstinspires.ftc.teamcode.methods;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Validation spots, the validation log format, and the competition criteria. SDK-free.
 *
 * Every observation carries the fingerprint of the model it was collected with. A summary only ever uses the
 * observations of one fingerprint, so changing any value that affects shooting (knots, target, pivot, turret
 * correction, region, margin, extrapolation, reach) discards all earlier validation evidence for promotion.
 * Every ball counts: re-tests add to the totals, never replace the first attempt, and a ball that did not
 * fire is a miss.
 */
public final class ShootingValidation {
    public static final String LOG = "validation.csv";
    public static final String HEADER = "utc_ms,session,fingerprint,kind,spot,mode,x,y,heading,distance,speed,turret,"
            + "hit,short,long,lateral,other,not_fired,latency_s,detail";

    public enum Mode { POSE, WAYPOINT }

    /** Kinds of validation lines. */
    public static final String VOLLEY = "VOLLEY", ZERO_CHECK = "ZERO_CHECK", BENCH = "BENCH";

    /** Spot definitions. Positions are robot-center targets; the logged pose is what counts. */
    public static final class Spot {
        public final String id; public final double x, y; public final String role;
        Spot(String id, double x, double y, String role) { this.id = id; this.x = x; this.y = y; this.role = role; }
    }

    /**
     * V1/V2 and V3/V4 are equal-distance pairs on opposite sides of the cell (about 44.5 and 55.2 in).
     * V2, V6, V9, V10 sit at or just past the region edge (inside the margin) and form the edge group.
     */
    public static final List<Spot> SPOTS = Collections.unmodifiableList(Arrays.asList(
            new Spot("V1", 36.0, 22.0, "pair A, left"),
            new Spot("V2", 88.5, 20.0, "pair A, right, upper edge"),
            new Spot("V3", 16.8, 27.6, "pair B, left (waypoint 7)"),
            new Spot("V4", 95.7, 12.0, "pair B, right"),
            new Spot("V5", 48.0, 20.0, "between stations"),
            new Spot("V6", 52.0, 27.0, "upper boundary"),
            new Spot("V7", 72.0, 17.0, "between stations"),
            new Spot("V8", 128.6, 14.2, "farthest point (waypoint 4)"),
            new Spot("V9", 121.0, 15.0, "far upper edge"),
            new Spot("V10", 13.0, 23.0, "left boundary")));
    public static final List<String> EDGE_GROUP = Arrays.asList("V2", "V6", "V9", "V10");
    public static final String[][] PAIRS = {{"V1", "V2"}, {"V3", "V4"}};
    /** A/B spots: waypoints 1 and 3, shot in pose mode and in waypoint mode. */
    public static final String[] AB_SPOTS = {"WP1", "WP3"};
    /** End-of-session repeat of V1. */
    public static final String REPEAT = "V1R";
    /** Bench checks that must each be recorded as passed with this fingerprint. */
    public static final List<String> BENCH_CHECKS = Collections.unmodifiableList(Arrays.asList(
            "CANCEL_STICKS", "CANCEL_B", "CANCEL_Y_AGAIN", "CANCEL_DPAD", "PUSH_DURING_FIRE_ABORTS",
            "OUT_OF_REGION_REFUSED", "WAYPOINT_LB_UNCHANGED"));

    public static final int BALLS_PER_VOLLEY = 4;
    public static final int MIN_MAIN_BALLS = 40;
    public static final double MIN_HIT_RATE = .90, MAX_SHORT_RATE = .05, MAX_LONG_RATE = .05;
    public static final int MAX_LATERAL = 1;
    public static final double MAX_LATENCY_P90_S = 2.5;
    public static final double MAX_ZERO_DRIFT_DEG = 1.0;
    public static final double POSITION_TOLERANCE_IN = 4;

    public static Spot spot(String id) {
        for (Spot s : SPOTS) if (s.id.equals(id)) return s;
        return null;
    }

    // ---------- Log lines ----------
    public static final class Observation {
        public final long utcMs; public final String session, fingerprint, kind, spot; public final Mode mode;
        public final double x, y, heading, distance, speed, turret;
        public final int hit, shortBalls, longBalls, lateral, other, notFired;
        public final double latencyS; public final String detail;

        public Observation(long utcMs, String session, String fingerprint, String kind, String spot, Mode mode,
                           double x, double y, double heading, double distance, double speed, double turret,
                           int hit, int shortBalls, int longBalls, int lateral, int other, int notFired,
                           double latencyS, String detail) {
            this.utcMs = utcMs; this.session = session; this.fingerprint = fingerprint; this.kind = kind;
            this.spot = spot; this.mode = mode; this.x = x; this.y = y; this.heading = heading;
            this.distance = distance; this.speed = speed; this.turret = turret; this.hit = hit;
            this.shortBalls = shortBalls; this.longBalls = longBalls; this.lateral = lateral; this.other = other;
            this.notFired = notFired; this.latencyS = latencyS; this.detail = detail == null ? "" : detail;
        }
        public int balls() { return hit + shortBalls + longBalls + lateral + other + notFired; }
        public String csv() {
            return String.format(Locale.US, "%d,%s,%s,%s,%s,%s,%.3f,%.3f,%.3f,%.3f,%.1f,%.3f,%d,%d,%d,%d,%d,%d,%.3f,%s",
                    utcMs, clean(session), fingerprint, kind, spot, mode, x, y, heading, distance, speed, turret,
                    hit, shortBalls, longBalls, lateral, other, notFired, latencyS, clean(detail));
        }
        public static Observation parse(String line) {
            String[] f = line.split(",", -1);
            if (f.length != 20) throw new IllegalArgumentException("expected 20 fields");
            return new Observation(Long.parseLong(f[0]), f[1], f[2], f[3], f[4], Mode.valueOf(f[5]),
                    d(f[6]), d(f[7]), d(f[8]), d(f[9]), d(f[10]), d(f[11]),
                    Integer.parseInt(f[12]), Integer.parseInt(f[13]), Integer.parseInt(f[14]),
                    Integer.parseInt(f[15]), Integer.parseInt(f[16]), Integer.parseInt(f[17]), d(f[18]), f[19]);
        }
        private static double d(String s) { return Double.parseDouble(s); }
        private static String clean(String s) { return s == null ? "" : s.replace(',', ';').replace('\n', ' '); }
    }

    public static Observation volley(long utcMs, String session, String fingerprint, String spot, Mode mode,
                                     double x, double y, double heading, double distance, double speed, double turret,
                                     int hit, int sh, int lg, int lateral, int other, int notFired, double latencyS) {
        return new Observation(utcMs, session, fingerprint, VOLLEY, spot, mode, x, y, heading, distance, speed, turret,
                hit, sh, lg, lateral, other, notFired, latencyS, "");
    }

    /** Turret zero check: measured offset from the zero mark, degrees, at the end of the session. */
    public static Observation zeroCheck(long utcMs, String session, String fingerprint, double offsetDeg) {
        return new Observation(utcMs, session, fingerprint, ZERO_CHECK, "-", Mode.POSE, Double.NaN, Double.NaN,
                Double.NaN, Double.NaN, Double.NaN, offsetDeg, 0, 0, 0, 0, 0, 0, Double.NaN, "");
    }

    public static Observation bench(long utcMs, String session, String fingerprint, String check, boolean passed) {
        return new Observation(utcMs, session, fingerprint, BENCH, check, Mode.POSE, Double.NaN, Double.NaN,
                Double.NaN, Double.NaN, Double.NaN, Double.NaN, 0, 0, 0, 0, 0, 0, Double.NaN, passed ? "PASS" : "FAIL");
    }

    /** Parses a log, keeping only lines of the given fingerprint. Malformed lines are counted, never fatal. */
    public static final class Log {
        public final List<Observation> lines = new ArrayList<>();
        public int skipped, otherFingerprints;
    }

    public static Log read(List<String> text, String fingerprint) {
        Log log = new Log();
        for (String line : text) {
            if (line.isEmpty() || line.startsWith("utc_ms")) continue;
            Observation o;
            try { o = Observation.parse(line); } catch (RuntimeException e) { log.skipped++; continue; }
            if (!o.fingerprint.equals(fingerprint)) { log.otherFingerprints++; continue; }
            log.lines.add(o);
        }
        return log;
    }

    // ---------- Criteria ----------
    public enum Verdict { PASS, FAIL, INCOMPLETE }

    public static final class Criterion {
        public final String name; public final Verdict verdict; public final String detail;
        Criterion(String name, Verdict verdict, String detail) { this.name = name; this.verdict = verdict; this.detail = detail; }
        @Override public String toString() { return verdict + " " + name + ": " + detail; }
    }

    public static final class Tally {
        public int balls, hit, shortBalls, longBalls, lateral, other, notFired, volleys;
        void add(Observation o) {
            volleys++; balls += o.balls(); hit += o.hit; shortBalls += o.shortBalls; longBalls += o.longBalls;
            lateral += o.lateral; other += o.other; notFired += o.notFired;
        }
        public double rate() { return balls == 0 ? Double.NaN : hit / (double) balls; }
        public String text() {
            return String.format(Locale.US, "%d/%d", hit, balls);
        }
    }

    public static final class Summary {
        public final String fingerprint;
        public final List<Criterion> criteria = new ArrayList<>();
        public final Map<String, Tally> spots = new LinkedHashMap<>();
        public final List<String> warnings = new ArrayList<>();
        public Tally main = new Tally();
        public double latencyP90 = Double.NaN;
        Summary(String fingerprint) { this.fingerprint = fingerprint; }
        public boolean passed() {
            if (criteria.isEmpty()) return false;
            for (Criterion c : criteria) if (c.verdict != Verdict.PASS) return false;
            return true;
        }
        /** Spots still needing a volley (first attempt, or a re-test after a volley of 2/4 or worse). */
        public List<String> todo() {
            List<String> out = new ArrayList<>();
            for (Map.Entry<String, Tally> e : spots.entrySet()) if (needsVolley(e.getKey(), e.getValue())) out.add(e.getKey());
            return out;
        }
        public Map<String, String> promotionMeta() {
            Map<String, String> m = new LinkedHashMap<>();
            m.put("validation.balls", String.valueOf(main.balls));
            m.put("validation.hits", String.valueOf(main.hit));
            m.put("validation.latency_p90_s", Double.isFinite(latencyP90) ? String.format(Locale.US, "%.2f", latencyP90) : "");
            for (Criterion c : criteria) m.put("validation.criterion." + c.name, c.verdict + " " + c.detail);
            return m;
        }
    }

    static boolean needsVolley(String spot, Tally t) {
        return t.volleys == 0 || (t.volleys == 1 && t.hit <= 2 && t.balls >= BALLS_PER_VOLLEY);
    }

    public static Summary summarize(Log log, ShootingModel model) {
        String fp = model.fingerprint();
        Summary s = new Summary(fp);
        Map<String, List<Observation>> bySpot = new LinkedHashMap<>();
        for (Spot sp : SPOTS) bySpot.put(sp.id, new ArrayList<>());
        for (String id : new String[]{"WP1", "WP3", REPEAT}) bySpot.put(id, new ArrayList<>());
        Tally abPose = new Tally(), abWaypoint = new Tally(), repeat = new Tally();
        List<Double> latencies = new ArrayList<>();
        Double zero = null;
        Map<String, Boolean> bench = new LinkedHashMap<>();

        for (Observation o : log.lines) {
            if (!o.fingerprint.equals(fp)) continue;
            if (ZERO_CHECK.equals(o.kind)) { zero = o.turret; continue; }
            if (BENCH.equals(o.kind)) { bench.put(o.spot, "PASS".equals(o.detail)); continue; }
            if (!VOLLEY.equals(o.kind)) continue;
            if (o.balls() != BALLS_PER_VOLLEY) { s.warnings.add(o.spot + " volley with " + o.balls() + " balls ignored"); continue; }
            Spot def = spot(o.spot.equals(REPEAT) ? "V1" : o.spot);
            if (def != null && Math.hypot(o.x - def.x, o.y - def.y) > POSITION_TOLERANCE_IN)
                s.warnings.add(String.format(Locale.US, "%s shot %.1f in from its spot", o.spot, Math.hypot(o.x - def.x, o.y - def.y)));
            if (o.mode == Mode.POSE && Double.isFinite(o.latencyS)) latencies.add(o.latencyS);
            if (o.spot.equals("WP1") || o.spot.equals("WP3")) {
                (o.mode == Mode.POSE ? abPose : abWaypoint).add(o);
                continue;
            }
            if (o.mode != Mode.POSE) { s.warnings.add(o.spot + " waypoint-mode volley ignored"); continue; }
            if (o.spot.equals(REPEAT)) { repeat.add(o); continue; }
            if (bySpot.containsKey(o.spot)) bySpot.get(o.spot).add(o);
        }

        // 1. Main set.
        Tally edge = new Tally();
        boolean anyBadSpot = false, incompleteSpot = false;
        StringBuilder bad = new StringBuilder();
        for (Spot sp : SPOTS) {
            Tally t = new Tally();
            List<Observation> vs = bySpot.get(sp.id);
            for (Observation o : vs) { t.add(o); s.main.add(o); if (EDGE_GROUP.contains(sp.id)) edge.add(o); }
            s.spots.put(sp.id, t);
            if (needsVolley(sp.id, t)) incompleteSpot = true;
            // 2. A spot fails if its re-test (or any later volley) is also 2/4 or worse.
            int poor = 0;
            for (Observation o : vs) if (o.hit <= 2) poor++;
            if (poor >= 2 || (vs.size() >= 2 && vs.get(vs.size() - 1).hit <= 2)) { anyBadSpot = true; bad.append(sp.id).append(' '); }
        }
        Tally m = s.main;
        if (m.balls < MIN_MAIN_BALLS || incompleteSpot) {
            s.criteria.add(new Criterion("hit_rate", Verdict.INCOMPLETE,
                    String.format(Locale.US, "%s balls so far, need %d with every spot shot", m.text(), MIN_MAIN_BALLS)));
        } else {
            boolean ok = m.rate() >= MIN_HIT_RATE - 1e-9 && m.shortBalls <= MAX_SHORT_RATE * m.balls + 1e-9
                    && m.longBalls <= MAX_LONG_RATE * m.balls + 1e-9 && m.lateral <= MAX_LATERAL;
            s.criteria.add(new Criterion("hit_rate", ok ? Verdict.PASS : Verdict.FAIL, String.format(Locale.US,
                    "%s = %.0f%% (need %.0f%%), short %d, long %d (each <= %.0f%%), lateral %d (<= %d), not fired %d",
                    m.text(), 100 * m.rate(), 100 * MIN_HIT_RATE, m.shortBalls, m.longBalls, 100 * MAX_SHORT_RATE,
                    m.lateral, MAX_LATERAL, m.notFired)));
        }
        // 2.
        s.criteria.add(new Criterion("no_bad_spot", anyBadSpot ? Verdict.FAIL : incompleteSpot ? Verdict.INCOMPLETE : Verdict.PASS,
                anyBadSpot ? "2/4 or worse after re-test at " + bad.toString().trim() : "every spot above 2/4 or recovered on re-test"));
        // 3. Edge group.
        s.criteria.add(rateCriterion("edge_group", edge, MIN_HIT_RATE, EDGE_GROUP.size() * BALLS_PER_VOLLEY, incompleteSpot));
        // 4. Equal-distance pairs: hit counts within one ball per volley, and no opposite short/long bias.
        boolean pairIncomplete = false, pairFail = false; StringBuilder pd = new StringBuilder();
        for (String[] p : PAIRS) {
            Tally a = s.spots.get(p[0]), b = s.spots.get(p[1]);
            if (a.balls == 0 || b.balls == 0) { pairIncomplete = true; continue; }
            double diff = Math.abs(a.rate() - b.rate());
            boolean opposite = (a.shortBalls >= 2 && b.longBalls >= 2) || (a.longBalls >= 2 && b.shortBalls >= 2);
            if (diff > .25 + 1e-9 || opposite) pairFail = true;
            pd.append(String.format(Locale.US, "%s %s vs %s %s (S%d/L%d vs S%d/L%d); ", p[0], a.text(), p[1], b.text(),
                    a.shortBalls, a.longBalls, b.shortBalls, b.longBalls));
        }
        s.criteria.add(new Criterion("equal_distance_pairs", pairFail ? Verdict.FAIL : pairIncomplete ? Verdict.INCOMPLETE : Verdict.PASS,
                pd.length() == 0 ? "not shot" : pd.toString().trim()));
        // 5. Farthest point.
        s.criteria.add(rateCriterion("farthest_V8", s.spots.get("V8"), .75, BALLS_PER_VOLLEY, false));
        // 6. A/B against waypoint mode at WP1 and WP3 (same session, same balls per mode).
        if (abPose.balls < 2 * BALLS_PER_VOLLEY || abWaypoint.balls < 2 * BALLS_PER_VOLLEY) {
            s.criteria.add(new Criterion("ab_vs_waypoints", Verdict.INCOMPLETE, String.format(Locale.US,
                    "pose %s, waypoint %s; need one volley of each mode at WP1 and WP3", abPose.text(), abWaypoint.text())));
        } else {
            boolean ok = abPose.rate() >= abWaypoint.rate() - 1e-9;
            s.criteria.add(new Criterion("ab_vs_waypoints", ok ? Verdict.PASS : Verdict.FAIL,
                    "pose " + abPose.text() + " vs waypoint " + abWaypoint.text()));
        }
        // 7. Repeat and turret zero.
        if (repeat.balls == 0 || zero == null) {
            s.criteria.add(new Criterion("repeat_and_zero", Verdict.INCOMPLETE,
                    "V1 repeat " + repeat.text() + ", turret zero check " + (zero == null ? "not recorded" : String.format(Locale.US, "%.1f deg", zero))));
        } else {
            boolean ok = repeat.rate() >= .75 - 1e-9 && Math.abs(zero) <= MAX_ZERO_DRIFT_DEG;
            s.criteria.add(new Criterion("repeat_and_zero", ok ? Verdict.PASS : Verdict.FAIL, String.format(Locale.US,
                    "V1 repeat %s (need 3/4), turret zero off by %.1f deg (limit %.1f)", repeat.text(), zero, MAX_ZERO_DRIFT_DEG)));
        }
        // 8. Latency from G1 Y press to first feed, real balls, pose mode.
        if (latencies.size() < SPOTS.size()) {
            s.criteria.add(new Criterion("latency", Verdict.INCOMPLETE, latencies.size() + " pose volleys timed, need " + SPOTS.size()));
        } else {
            s.latencyP90 = percentile(latencies, .9);
            s.criteria.add(new Criterion("latency", s.latencyP90 <= MAX_LATENCY_P90_S ? Verdict.PASS : Verdict.FAIL,
                    String.format(Locale.US, "p90 %.2f s over %d volleys (limit %.1f s)", s.latencyP90, latencies.size(), MAX_LATENCY_P90_S)));
        }
        // 9. Bench checks.
        List<String> missing = new ArrayList<>(), failed = new ArrayList<>();
        for (String c : BENCH_CHECKS) {
            Boolean r = bench.get(c);
            if (r == null) missing.add(c); else if (!r) failed.add(c);
        }
        s.criteria.add(new Criterion("bench_checks", !failed.isEmpty() ? Verdict.FAIL : !missing.isEmpty() ? Verdict.INCOMPLETE : Verdict.PASS,
                !failed.isEmpty() ? "failed " + failed : !missing.isEmpty() ? "missing " + missing : "all " + BENCH_CHECKS.size() + " passed"));
        // The model itself must still be usable.
        List<String> problems = model.problems();
        s.criteria.add(new Criterion("model_usable", problems.isEmpty() ? Verdict.PASS : Verdict.FAIL,
                problems.isEmpty() ? "no model problems" : problems.toString()));
        return s;
    }

    private static Criterion rateCriterion(String name, Tally t, double need, int minBalls, boolean incomplete) {
        if (t.balls < minBalls || incomplete)
            return new Criterion(name, Verdict.INCOMPLETE, t.text() + " so far");
        boolean ok = t.rate() >= need - 1e-9;
        return new Criterion(name, ok ? Verdict.PASS : Verdict.FAIL,
                String.format(Locale.US, "%s = %.0f%% (need %.0f%%)", t.text(), 100 * t.rate(), 100 * need));
    }

    static double percentile(List<Double> values, double p) {
        List<Double> v = new ArrayList<>(values);
        Collections.sort(v);
        int idx = (int) Math.ceil(p * v.size()) - 1;
        return v.get(Math.max(0, Math.min(v.size() - 1, idx)));
    }
}
