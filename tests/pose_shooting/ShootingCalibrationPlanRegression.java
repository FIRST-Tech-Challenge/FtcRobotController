package org.firstinspires.ftc.teamcode.methods;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public final class ShootingCalibrationPlanRegression {
    static void check(boolean ok, String m) { if (!ok) throw new AssertionError(m); }

    /** Simulated truth: scoring-range center is the old-data curve + 15, width 70. */
    static double truth(double d) { return ShootingCalibrationPlan.oldDataPrior(d) + 15; }

    static void runStation(ShootingCalibrationPlan plan, List<String> log, int st, double d) {
        for (int n = 0; n < 12; n++) {
            ShootingCalibrationPlan.State state = ShootingCalibrationPlan.replay(log);
            ScoringRangeEstimator e = plan.estimator(state, st);
            if (e.accepted()) return;
            double s = e.nextSpeed();
            if (Double.isNaN(s)) return;
            double c = truth(d);
            int sh = s < c - 35 ? 4 : 0, lg = s > c + 35 ? 4 : 0;
            log.add(ShootingCalibrationPlan.volley(1000 + log.size(), "T", st, 0, 0, 90, d, s,
                    4 - sh - lg, sh, lg, 0, 0, 0).csv());
        }
    }

    public static void main(String[] args) {
        ShootingModel g = ShootingModel.initialGeometry();
        ShootingCalibrationPlan plan = new ShootingCalibrationPlan(g);
        double[] need = g.requiredDistanceRange();
        check(plan.windowHi(0) <= need[0] + 1e-9 && plan.windowLo(4) >= need[1] - 1e-9, "End stations bracket the region");
        // Worst-case placement inside every window still satisfies the knot-gap limit.
        for (int i = 0; i + 1 < ShootingCalibrationPlan.STATIONS; i++) {
            double gap = plan.windowHi(i + 1) - plan.windowLo(i);
            check(gap <= ShootingModel.MAX_KNOT_GAP_IN, "Worst-case gap " + i + ": " + gap);
            check(plan.windowLo(i + 1) - plan.windowHi(i) >= ShootingModel.MIN_KNOT_GAP_IN, "Minimum gap " + i);
        }
        check(!plan.inWindow(1, Double.NaN) && plan.inWindow(2, plan.targetDistance(2)), "Window check");

        // Observation CSV round trip and malformed-line handling.
        ShootingCalibrationPlan.Observation o = ShootingCalibrationPlan.volley(5, "S", 2, 20.5, 21, 89.5, 56.1, 1510, 3, 1, 0, 0, 0, 0);
        ShootingCalibrationPlan.Observation p = ShootingCalibrationPlan.Observation.parse(o.csv());
        check(p.station == 2 && p.speed == 1510 && p.hit == 3 && p.shortBalls == 1, "CSV round trip");
        List<String> log = new ArrayList<>();
        log.add(ShootingCalibrationPlan.HEADER);
        log.add("garbage,line");
        log.add("1,S,VOLLEY,9,0,0,0,0,1500,4,0,0,0,0,0");
        ShootingCalibrationPlan.State st = ShootingCalibrationPlan.replay(log);
        check(st.skippedLines == 2, "Malformed and out-of-range lines skipped: " + st.skippedLines);

        // No candidate with fewer than two accepted stations; calibration problems listed.
        check(plan.candidate(st) == null && !plan.calibrationProblems(st).isEmpty(), "No early candidate");

        // Full simulated calibration in an order that uses neighbor priors.
        int[] order = {2, 0, 4, 1, 3};
        for (int s : order) runStation(plan, log, s, plan.targetDistance(s));
        st = ShootingCalibrationPlan.replay(log);
        ShootingModel m = plan.candidate(st);
        check(m != null && m.knotCount() == 5, "Five knots");
        check(plan.calibrationProblems(st).isEmpty(), "Calibration complete: " + plan.calibrationProblems(st));
        for (int i = 0; i < 5; i++) {
            double err = Math.abs(m.knotSpeed(i) - truth(m.knotDistance(i)));
            check(err <= 20, "Knot " + i + " within 20 of truth: " + err);
        }
        int total = 0;
        for (List<ShootingCalibrationPlan.Observation> v : st.stations) total += v.size();
        check(total <= 5 * ScoringRangeEstimator.MAX_VOLLEYS, "Volley budget");

        // Reset of one station discards only its volleys; survives replay (restart).
        log.add(ShootingCalibrationPlan.reset(99999, "T", 3).csv());
        st = ShootingCalibrationPlan.replay(log);
        check(st.stations.get(3).isEmpty() && !st.stations.get(2).isEmpty(), "Reset is per station");
        check(plan.candidate(st).knotCount() == 4, "Reset station dropped from candidate");
        check(!plan.calibrationProblems(st).isEmpty(), "Incomplete calibration reported");
        // Neighbor-based prior for the reset station is close to truth.
        double prior = plan.priorFor(st, 3);
        check(Math.abs(prior - truth(plan.targetDistance(3))) < 25, "Neighbor prior: " + prior);

        // UNDO removes only the last volley of that station.
        List<String> u = new ArrayList<>(log);
        int before = ShootingCalibrationPlan.replay(u).stations.get(2).size();
        u.add(ShootingCalibrationPlan.undo(1, "T", 2).csv());
        check(ShootingCalibrationPlan.replay(u).stations.get(2).size() == before - 1, "Undo removes one volley");

        // Ball labels.
        BallLabels b = new BallLabels();
        b.add(BallLabels.Label.HIT); b.add(BallLabels.Label.SHORT); b.undo(); b.add(BallLabels.Label.LONG);
        b.add(BallLabels.Label.HIT); b.add(BallLabels.Label.NOT_FIRED);
        check(b.complete() && !b.add(BallLabels.Label.HIT) && b.count(BallLabels.Label.HIT) == 2
                && b.count(BallLabels.Label.SHORT) == 0 && b.count(BallLabels.Label.LONG) == 1, "Ball labels: " + b.text());

        // Station placed outside its window is flagged.
        List<String> off = new ArrayList<>(log);
        off.add(ShootingCalibrationPlan.volley(1, "T", 3, 0, 0, 90, plan.targetDistance(3) + 6, 1550, 4, 0, 0, 0, 0, 0).csv());
        boolean flagged = false;
        for (String s : plan.calibrationProblems(ShootingCalibrationPlan.replay(off))) flagged |= s.contains("outside");
        check(flagged, "Out-of-window station flagged");
        System.out.printf(Locale.US, "ShootingCalibrationPlan windows (%.1f-%.1f in), log replay, reset, priors and knot building passed (%d volleys)%n",
                need[0], need[1], total);
    }
}
