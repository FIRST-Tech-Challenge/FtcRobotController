package org.firstinspires.ftc.teamcode.methods;

import java.util.ArrayList;
import java.util.List;

public final class ShootingValidationRegression {
    static void check(boolean ok, String m) { if (!ok) throw new AssertionError(m); }
    static ShootingValidation.Criterion crit(ShootingValidation.Summary s, String name) {
        for (ShootingValidation.Criterion c : s.criteria) if (c.name.equals(name)) return c;
        throw new AssertionError("no criterion " + name);
    }
    static long t = 1;
    static void shoot(List<String> log, String fp, String spot, ShootingValidation.Mode mode, int hit, int sh, int lg, int lat, double latency) {
        ShootingValidation.Spot s = ShootingValidation.spot(spot.equals("V1R") ? "V1" : spot);
        double x = s == null ? 59.5 : s.x, y = s == null ? 15.2 : s.y;
        log.add(ShootingValidation.volley(t++, "sess", fp, spot, mode, x, y, 90, 50, 1500, 0,
                hit, sh, lg, lat, 0, 4 - hit - sh - lg - lat, latency).csv());
    }

    public static void main(String[] args) {
        ShootingModel g = ShootingModel.initialGeometry();
        ShootingModel m = g.withKnots(new double[]{27.5, 42.8, 56.1, 69.4, 84.7},
                new double[]{1550, 1490, 1520, 1600, 1790}, new double[5]);
        check(m.problems().isEmpty(), "test model usable: " + m.problems());
        String fp = m.fingerprint();

        // Every spot is shootable in the default region, and pairs really are equal-distance.
        for (ShootingValidation.Spot s : ShootingValidation.SPOTS) {
            ShootingModel.Solution sol = m.evaluate(s.x, s.y, 90);
            check(sol.ok(), s.id + " evaluates OK: " + sol.status + " " + sol.reason);
        }
        for (String[] p : ShootingValidation.PAIRS) {
            ShootingValidation.Spot a = ShootingValidation.spot(p[0]), b = ShootingValidation.spot(p[1]);
            double da = m.evaluate(a.x, a.y, 90).distance, db = m.evaluate(b.x, b.y, 90).distance;
            check(Math.abs(da - db) < 1, "Pair " + p[0] + "/" + p[1] + " distances " + da + " " + db);
        }

        // A complete passing session.
        List<String> log = new ArrayList<>();
        log.add(ShootingValidation.HEADER);
        for (ShootingValidation.Spot s : ShootingValidation.SPOTS) shoot(log, fp, s.id, ShootingValidation.Mode.POSE, 4, 0, 0, 0, 1.6);
        shoot(log, fp, "V5", ShootingValidation.Mode.POSE, 3, 1, 0, 0, 1.7);   // extra volley, counts
        for (String w : ShootingValidation.AB_SPOTS) {
            shoot(log, fp, w, ShootingValidation.Mode.POSE, 4, 0, 0, 0, 1.5);
            shoot(log, fp, w, ShootingValidation.Mode.WAYPOINT, 3, 1, 0, 0, Double.NaN);
        }
        shoot(log, fp, "V1R", ShootingValidation.Mode.POSE, 3, 0, 1, 0, 1.6);
        log.add(ShootingValidation.zeroCheck(t++, "sess", fp, .6).csv());
        for (String c : ShootingValidation.BENCH_CHECKS) log.add(ShootingValidation.bench(t++, "sess", fp, c, true).csv());
        log.add("broken,line");
        ShootingValidation.Log parsed = ShootingValidation.read(log, fp);
        check(parsed.skipped == 1, "Malformed line skipped");
        ShootingValidation.Summary s = ShootingValidation.summarize(parsed, m);
        check(s.passed(), "Complete session passes: " + s.criteria);
        check(s.main.balls == 44 && s.main.hit == 43, "Every ball counts: " + s.main.text());
        check(s.todo().isEmpty(), "Nothing left to shoot");
        check(s.promotionMeta().get("validation.hits").equals("43"), "Promotion metadata");

        // Fingerprint binding: any change to the model makes the evidence unusable.
        ShootingModel moved = new ShootingModel(m.targetX + .5, m.targetY, m.pivotForward, m.pivotLeft, m.turretCorrectionDeg,
                new double[]{27.5, 42.8, 56.1, 69.4, 84.7}, new double[]{1550, 1490, 1520, 1600, 1790}, new double[5],
                ShootingModel.INITIAL_REGION, m.marginIn, m.extrapolationIn);
        ShootingValidation.Log other = ShootingValidation.read(log, moved.fingerprint());
        check(other.lines.isEmpty() && other.otherFingerprints > 0, "Other-fingerprint lines excluded");
        check(!ShootingValidation.summarize(other, moved).passed(), "Changed target has no validation");
        ShootingModel margin = m.withMargin(m.marginIn + 1);
        check(!margin.fingerprint().equals(fp) && !ShootingValidation.summarize(ShootingValidation.read(log, margin.fingerprint()), margin).passed(),
                "Changed margin has no validation");
        // Lines of the wrong fingerprint passed directly are ignored too.
        check(!ShootingValidation.summarize(parsed, moved).passed(), "Summary filters by its own fingerprint");

        // Incomplete: missing spots, zero check, bench.
        List<String> partial = new ArrayList<>(log.subList(0, 6));
        ShootingValidation.Summary p = ShootingValidation.summarize(ShootingValidation.read(partial, fp), m);
        check(!p.passed() && crit(p, "hit_rate").verdict == ShootingValidation.Verdict.INCOMPLETE, "Partial is incomplete");
        check(p.todo().contains("V6") && !p.todo().contains("V1"), "Todo lists unshot spots: " + p.todo());
        check(crit(p, "bench_checks").verdict == ShootingValidation.Verdict.INCOMPLETE, "Bench missing");

        // Re-test rule: a 2/4 first volley needs a re-test; recovering passes, a second poor volley fails.
        List<String> base = new ArrayList<>();
        for (String line : log) if (!line.contains(",V7,")) base.add(line);
        List<String> poorOnce = new ArrayList<>(base);
        shoot(poorOnce, fp, "V7", ShootingValidation.Mode.POSE, 2, 2, 0, 0, 1.6);
        ShootingValidation.Summary r1 = ShootingValidation.summarize(ShootingValidation.read(poorOnce, fp), m);
        check(r1.todo().equals(java.util.Collections.singletonList("V7")) && !r1.passed()
                && crit(r1, "no_bad_spot").verdict == ShootingValidation.Verdict.INCOMPLETE, "Poor first volley needs a re-test: " + r1.todo());
        List<String> recovered = new ArrayList<>(poorOnce);
        shoot(recovered, fp, "V7", ShootingValidation.Mode.POSE, 4, 0, 0, 0, 1.6);
        ShootingValidation.Summary r2 = ShootingValidation.summarize(ShootingValidation.read(recovered, fp), m);
        check(crit(r2, "no_bad_spot").verdict == ShootingValidation.Verdict.PASS, "Recovered re-test passes the spot rule");
        check(r2.main.balls == 48 && r2.main.hit == 45, "Both V7 volleys count: " + r2.main.text());
        check(crit(r2, "hit_rate").verdict == ShootingValidation.Verdict.FAIL, "...and the poor volley drags the rate below 90%: " + crit(r2, "hit_rate"));
        List<String> twice = new ArrayList<>(poorOnce);
        shoot(twice, fp, "V7", ShootingValidation.Mode.POSE, 2, 0, 2, 0, 1.6);
        check(crit(ShootingValidation.summarize(ShootingValidation.read(twice, fp), m), "no_bad_spot").verdict == ShootingValidation.Verdict.FAIL,
                "Second poor volley fails the spot");

        // Short/long and lateral limits, not-fired as a miss.
        List<String> shorts = new ArrayList<>();
        for (String line : log) if (!line.contains(",V9,") && !line.contains(",V10,") && !line.contains(",V3,")) shorts.add(line);
        shoot(shorts, fp, "V9", ShootingValidation.Mode.POSE, 3, 1, 0, 0, 1.6);
        shoot(shorts, fp, "V10", ShootingValidation.Mode.POSE, 3, 1, 0, 0, 1.6);
        shoot(shorts, fp, "V3", ShootingValidation.Mode.POSE, 3, 1, 0, 0, 1.6);   // 41/44 = 93% but 3 short > 5% of 44
        ShootingValidation.Summary sh = ShootingValidation.summarize(ShootingValidation.read(shorts, fp), m);
        check(sh.main.hit == 40 && crit(sh, "hit_rate").verdict == ShootingValidation.Verdict.FAIL, "Short bias fails: " + crit(sh, "hit_rate"));
        List<String> notFired = new ArrayList<>();
        for (String line : log) if (!line.contains(",V6,")) notFired.add(line);
        shoot(notFired, fp, "V6", ShootingValidation.Mode.POSE, 3, 0, 0, 0, 1.6);   // one not fired
        ShootingValidation.Summary nf = ShootingValidation.summarize(ShootingValidation.read(notFired, fp), m);
        check(nf.main.notFired == 1 && nf.main.hit == 42 && nf.main.balls == 44, "Not-fired ball is a miss");

        // Equal-distance pair with opposite bias fails even with good totals.
        List<String> pair = new ArrayList<>();
        for (String line : log) if (!line.contains(",V1,") && !line.contains(",V2,")) pair.add(line);
        shoot(pair, fp, "V1", ShootingValidation.Mode.POSE, 2, 2, 0, 0, 1.6);
        shoot(pair, fp, "V1", ShootingValidation.Mode.POSE, 4, 0, 0, 0, 1.6);
        shoot(pair, fp, "V2", ShootingValidation.Mode.POSE, 2, 0, 2, 0, 1.6);
        shoot(pair, fp, "V2", ShootingValidation.Mode.POSE, 4, 0, 0, 0, 1.6);
        check(crit(ShootingValidation.summarize(ShootingValidation.read(pair, fp), m), "equal_distance_pairs").verdict
                == ShootingValidation.Verdict.FAIL, "Opposite short/long bias in a pair fails");

        // A/B: pose must be at least as good as waypoints.
        List<String> ab = new ArrayList<>();
        for (String line : log) if (!line.contains(",WP1,") && !line.contains(",WP3,")) ab.add(line);
        for (String w : ShootingValidation.AB_SPOTS) {
            shoot(ab, fp, w, ShootingValidation.Mode.POSE, 3, 1, 0, 0, 1.5);
            shoot(ab, fp, w, ShootingValidation.Mode.WAYPOINT, 4, 0, 0, 0, Double.NaN);
        }
        check(crit(ShootingValidation.summarize(ShootingValidation.read(ab, fp), m), "ab_vs_waypoints").verdict
                == ShootingValidation.Verdict.FAIL, "Pose worse than waypoints fails");

        // Zero drift, latency, bench failure, V8.
        List<String> late = new ArrayList<>(log);
        late.add(ShootingValidation.zeroCheck(t++, "sess", fp, 1.4).csv());
        late.add(ShootingValidation.bench(t++, "sess", fp, "CANCEL_B", false).csv());
        for (int i = 0; i < 3; i++) shoot(late, fp, "WP1", ShootingValidation.Mode.POSE, 4, 0, 0, 0, 3.5);
        ShootingValidation.Summary lt = ShootingValidation.summarize(ShootingValidation.read(late, fp), m);
        check(crit(lt, "repeat_and_zero").verdict == ShootingValidation.Verdict.FAIL, "Turret zero drift fails");
        check(crit(lt, "bench_checks").verdict == ShootingValidation.Verdict.FAIL, "Latest bench result counts");
        check(crit(lt, "latency").verdict == ShootingValidation.Verdict.FAIL && lt.latencyP90 == 3.5, "Latency p90: " + lt.latencyP90);
        List<String> far = new ArrayList<>();
        for (String line : log) if (!line.contains(",V8,")) far.add(line);
        shoot(far, fp, "V8", ShootingValidation.Mode.POSE, 2, 0, 2, 0, 1.6);
        shoot(far, fp, "V8", ShootingValidation.Mode.POSE, 3, 0, 1, 0, 1.6);
        check(crit(ShootingValidation.summarize(ShootingValidation.read(far, fp), m), "farthest_V8").verdict
                == ShootingValidation.Verdict.FAIL, "V8 5/8 fails the 3/4 criterion");

        // An unusable model never passes, whatever the log says.
        ShootingModel two = g.withKnots(new double[]{40, 55}, new double[]{1490, 1520}, new double[2]);
        List<String> relabeled = new ArrayList<>();
        for (String line : log) relabeled.add(line.replace(fp, two.fingerprint()));
        ShootingValidation.Summary u = ShootingValidation.summarize(ShootingValidation.read(relabeled, two.fingerprint()), two);
        check(!u.passed() && crit(u, "model_usable").verdict == ShootingValidation.Verdict.FAIL, "Unusable model fails");
        System.out.println("ShootingValidation spots, fingerprint binding, re-tests, bias limits, pairs, A/B, zero, latency, bench and V8 passed");
    }
}
