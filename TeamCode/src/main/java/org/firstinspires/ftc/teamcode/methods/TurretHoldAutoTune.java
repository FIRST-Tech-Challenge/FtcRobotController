package org.firstinspires.ftc.teamcode.methods;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** Hardware-independent stationary search. All angles remain relative to the forward zero at START. */
public final class TurretHoldAutoTune {
    public static final double TRAVEL_LIMIT = 15;
    private static final double[] TARGETS = {2, -2, 6, -6, 0, 0, 0};
    /**
     * Disturbance trials: the last two hold 0 deg after an open-loop shove (+ then -) like a chassis
     * turn or ball impact. The shove lasts at most KICK_SECONDS and ends early at KICK_DEG of travel.
     */
    private static final int[] KICK = {0, 0, 0, 0, 0, 1, -1};
    private static final double KICK_SECONDS = .15, KICK_DEG = 3, KICK_EXTRA_POWER = .15;
    private static final double TRIAL_SECONDS = 2.5, ACCURACY = .5;
    private enum Phase { NOISE, POSITIVE, REST, NEGATIVE, CENTER, TRIAL, DONE, ABORTED }
    private Phase phase = Phase.NOISE;
    private double phaseAt = Double.NaN, previousTime = Double.NaN, stableAt = Double.NaN;
    private double noiseMin = Double.POSITIVE_INFINITY, noiseMax = Double.NEGATIVE_INFINITY;
    private int noiseSamples, stage, candidate, trial;
    private double frictionOrigin, positiveBreakaway, negativeBreakaway, lastPower;
    private double trialAt, trialOrigin, target, tailSquare, tailTime, tailWorst, overshoot;
    private double settledAt = Double.NaN;
    private boolean kickDone;
    private int lastPowerSign;
    private String status = "Measuring stationary encoder noise";
    private TurretHoldControl.Settings seed, settings = TurretHoldControl.DEFAULT;
    private Result current, stageBest, baseline, validation;
    private final List<TurretHoldControl.Settings> candidates = new ArrayList<>();
    private final List<Result> results = new ArrayList<>();

    public static final class Result {
        public final TurretHoldControl.Settings settings;
        public final String stage;
        public int trials, failed, reversals;
        public double worst, overshoot, effort, settleSeconds;
        private double square, seconds;
        Result(TurretHoldControl.Settings settings, String stage) {
            this.settings = settings;
            this.stage = stage;
        }
        public double rms() { return seconds == 0 ? Double.POSITIVE_INFINITY : Math.sqrt(square / seconds); }
        // Fixed accuracy band for every tolerance: a loose deadband cannot grade itself as accurate.
        public double score() {
            return failed * 1000 + worst * 10 + rms() * 5 + reversals * .15
                    + effort * .2 + overshoot * .2 + settleSeconds * .1;
        }
        public String summary() {
            return String.format(Locale.US,
                    "%s %s failed=%d/%d RMS=%.3f worst=%.3f overshoot=%.3f reversals=%d effort=%.3f settle=%.2fs score=%.2f",
                    stage, label(settings), failed, trials, rms(), worst, overshoot, reversals, effort,
                    trials == 0 ? 0 : settleSeconds / trials, score());
        }
    }

    public double update(double now, double angle, double velocity) {
        if (finished()) return 0;
        if (!Double.isFinite(now) || !Double.isFinite(angle) || !Double.isFinite(velocity)) {
            return stop("Non-finite feedback/time");
        }
        double dt = Double.isNaN(previousTime) ? 0 : now - previousTime;
        if (!Double.isNaN(previousTime) && (dt <= 0 || dt > .15)) return stop("Loop timing fault");
        previousTime = now;
        if (Math.abs(angle) >= TRAVEL_LIMIT) return stop("15 degree travel limit");
        if (Double.isNaN(phaseAt)) phaseAt = now;
        double elapsed = now - phaseAt;
        double power = 0;
        switch (phase) {
            case NOISE:
                if (Math.abs(angle) > 1 || Math.abs(velocity) > 2) return stop("Keep turret stationary during noise measurement");
                noiseMin = Math.min(noiseMin, angle);
                noiseMax = Math.max(noiseMax, angle);
                noiseSamples++;
                if (elapsed >= 2) {
                    if (noiseSamples < 20) return stop("Insufficient stationary samples");
                    frictionOrigin = angle;
                    enter(Phase.POSITIVE, now, "Measuring positive breakaway power");
                }
                break;
            case POSITIVE:
            case NEGATIVE:
                int direction = phase == Phase.POSITIVE ? 1 : -1;
                double travel = (angle - frictionOrigin) * direction;
                if (travel < -.5) return stop("Wrong motor/encoder direction during breakaway probe");
                if (travel >= .5) {
                    if (direction > 0) {
                        positiveBreakaway = Math.abs(lastPower);
                        enter(Phase.REST, now, "Braking before opposite-direction probe");
                    } else {
                        negativeBreakaway = Math.abs(lastPower);
                        double minimum = Math.max(positiveBreakaway, negativeBreakaway);
                        seed = new TurretHoldControl.Settings(.04, .004, minimum, .25);
                        settings = seed;
                        enter(Phase.CENTER, now, "Returning to forward zero");
                    }
                } else {
                    if (elapsed >= 4) return stop("No breakaway below 40% power");
                    power = direction * Math.min(.4, .02 + .02 * Math.floor(elapsed / .2));
                }
                break;
            case REST:
                if (Math.abs(velocity) <= 2) {
                    if (Double.isNaN(stableAt)) stableAt = now;
                    if (now - stableAt >= .3) {
                        frictionOrigin = angle;
                        enter(Phase.NEGATIVE, now, "Measuring negative breakaway power");
                    }
                } else stableAt = Double.NaN;
                if (elapsed > 3) return stop("Turret did not stop between probes");
                break;
            case CENTER:
                power = TurretHoldControl.power(seed, 0, angle, velocity, .5);
                if (Math.abs(angle) <= .5 && Math.abs(velocity) <= 2) {
                    if (Double.isNaN(stableAt)) stableAt = now;
                    if (now - stableAt >= .3) {
                        stage = 0;
                        prepareStage();
                        beginCandidate(now, angle);
                        power = 0;
                    }
                } else stableAt = Double.NaN;
                if (elapsed > 5) return stop("Unable to center after breakaway measurement");
                break;
            case TRIAL:
                int kick = KICK[trial % KICK.length];
                if (kick != 0 && !kickDone && (now - trialAt >= KICK_SECONDS || Math.abs(angle - target) >= KICK_DEG)) kickDone = true;
                power = kick != 0 && !kickDone ? kick * Math.min(.4, breakaway() + KICK_EXTRA_POWER)
                        : TurretHoldControl.power(settings, target, angle, velocity, settings.toleranceDeg);
                double error = Math.abs(target - angle);
                double age = now - trialAt;
                int sign = Math.abs(power) < .01 || (kick != 0 && !kickDone) ? 0 : (power > 0 ? 1 : -1);
                if (sign != 0) {
                    if (lastPowerSign != 0 && sign != lastPowerSign) current.reversals++;
                    lastPowerSign = sign;
                }
                if (kick == 0 || kickDone) current.effort += Math.abs(power) * dt;
                overshoot = Math.max(overshoot, Math.max(0, (angle - target) * Math.signum(target - trialOrigin)));
                if (error <= ACCURACY && Math.abs(velocity) <= 2) {
                    if (Double.isNaN(settledAt)) settledAt = now;
                } else settledAt = Double.NaN;
                if (age >= TRIAL_SECONDS - .75) {
                    tailSquare += error * error * dt;
                    tailTime += dt;
                    tailWorst = Math.max(tailWorst, error);
                }
                if (age >= TRIAL_SECONDS) {
                    finishTrial(now);
                    trial++;
                    if (trial < TARGETS.length * (stage == 5 ? 2 : 1)) beginTrial(now, angle);
                    else finishCandidate(now, angle);
                    power = 0;
                }
                break;
            default:
                break;
        }
        lastPower = power;
        return finished() ? 0 : Math.max(-.4, Math.min(.4, power));
    }

    private void enter(Phase next, double now, String message) {
        phase = next;
        phaseAt = now;
        stableAt = Double.NaN;
        status = message;
    }

    private void prepareStage() {
        candidates.clear();
        stageBest = null;
        candidate = 0;
        if (stage == 0) { candidates.add(TurretHoldControl.DEFAULT); return; }
        candidates.add(seed); // Retest the incumbent so a stage cannot silently replace it with worse settings.
        if (stage == 5) return;
        // Previous production KP .10 was the top of the old list; .15/.20 test whether stiffer is better.
        double[] values = stage == 1 ? new double[]{.01, .025, .05, .10, .15, .20}
                : stage == 2 ? new double[]{0, .0015, .004, .008}
                : stage == 3 ? new double[]{0, .5 * breakaway(), breakaway(), Math.min(.4, 1.15 * breakaway())}
                : new double[]{0, .10, .25, .50};
        for (double value : values) {
            TurretHoldControl.Settings s = new TurretHoldControl.Settings(
                    stage == 1 ? value : seed.kp, stage == 2 ? value : seed.kd,
                    stage == 3 ? value : seed.minimumPower, stage == 4 ? value : seed.toleranceDeg);
            boolean duplicate = false;
            for (TurretHoldControl.Settings existing : candidates) {
                if (existing.kp == s.kp && existing.kd == s.kd && existing.minimumPower == s.minimumPower
                        && existing.toleranceDeg == s.toleranceDeg) duplicate = true;
            }
            if (!duplicate) candidates.add(s);
        }
    }

    private void beginCandidate(double now, double angle) {
        settings = candidates.get(candidate);
        current = new Result(settings, stageName());
        trial = 0;
        phase = Phase.TRIAL;
        beginTrial(now, angle);
    }

    private void beginTrial(double now, double angle) {
        target = TARGETS[trial % TARGETS.length];
        trialAt = now;
        trialOrigin = angle;
        tailSquare = tailTime = tailWorst = overshoot = 0;
        settledAt = Double.NaN;
        lastPowerSign = 0;
        kickDone = KICK[trial % KICK.length] == 0;
        status = stageName() + ": candidate " + (candidate + 1) + "/" + candidates.size()
                + ", trial " + (trial + 1) + "/" + (TARGETS.length * (stage == 5 ? 2 : 1));
    }

    private void finishTrial(double now) {
        current.trials++;
        boolean stable = !Double.isNaN(settledAt) && now - settledAt >= .3;
        if (tailTime == 0 || tailWorst > ACCURACY || !stable) current.failed++;
        current.square += tailSquare;
        current.seconds += tailTime;
        current.worst = Math.max(current.worst, tailWorst);
        current.overshoot = Math.max(current.overshoot, overshoot);
        current.settleSeconds += stable ? settledAt - trialAt + .3 : TRIAL_SECONDS;
    }

    private void finishCandidate(double now, double angle) {
        results.add(current);
        if (stageBest == null || current.score() < stageBest.score()) stageBest = current;
        if (stage == 0) baseline = current;
        if (stage == 5) {
            validation = current;
            enter(Phase.DONE, now, current.failed == 0 ? "Validation complete; review recommendation" : "Validation failed; no recommendation");
            return;
        }
        candidate++;
        if (candidate < candidates.size()) { beginCandidate(now, angle); return; }
        if (stage != 0) seed = stageBest.settings;
        stage++;
        prepareStage();
        beginCandidate(now, angle);
    }

    private double stop(String reason) { abort(reason); return 0; }
    public void abort(String reason) { phase = Phase.ABORTED; status = "ABORTED: " + reason; lastPower = 0; }
    public boolean finished() { return phase == Phase.DONE || phase == Phase.ABORTED; }
    public boolean recommended() { return phase == Phase.DONE && validation != null && validation.failed == 0; }
    public String status() { return status; }
    public String phaseName() { return phase.name(); }
    public String stageName() { return new String[]{"Baseline", "Proportional gain", "Velocity damping", "Minimum power", "Tolerance", "Validation"}[stage]; }
    public double target() { return phase == Phase.TRIAL ? target : 0; }
    public double breakaway() { return Math.max(positiveBreakaway, negativeBreakaway); }
    public TurretHoldControl.Settings settings() { return settings; }
    public static String label(TurretHoldControl.Settings s) {
        return String.format(Locale.US, "KP=%.4f KD=%.4f minimum=%.3f tolerance=%.2fdeg", s.kp, s.kd, s.minimumPower, s.toleranceDeg);
    }
    public String report() {
        StringBuilder out = new StringBuilder("Turret hold auto tune\n").append(status).append('\n');
        out.append(String.format(Locale.US, "Noise peak-to-peak=%.3fdeg; encoder tick=%.3fdeg; breakaway +=%.3f -=%.3f\n",
                noiseSamples == 0 ? Double.NaN : noiseMax - noiseMin, 1 / CoordinateTurretControl.TICKS_PER_DEGREE,
                positiveBreakaway, negativeBreakaway));
        out.append("Targets: +2,-2,+6,-6,0deg, then hold 0 after a + and a - shove (breakaway+0.15 power, <=0.15s or 3deg); limit +/-15deg; cap 0.40; fixed acceptance +/-0.5deg and <=2deg/s, settled 0.3s.\n");
        out.append("Ranking: failed*1000 + worst*10 + RMS*5 + reversals*.15 + effort*.2 + overshoot*.2 + settling*.1.\n");
        for (Result result : results) out.append(result.summary()).append('\n');
        if (baseline != null) out.append("BASELINE: ").append(baseline.summary()).append('\n');
        if (recommended()) {
            out.append("RECOMMENDED (two repeated validation sequences): ").append(label(validation.settings)).append('\n');
            out.append("new TurretHoldControl.Settings(").append(validation.settings.kp).append(", ")
                    .append(validation.settings.kd).append(", ").append(validation.settings.minimumPower)
                    .append(", ").append(validation.settings.toleranceDeg).append(");\n");
        } else out.append("NO VALIDATED RECOMMENDATION.\n");
        return out.append("No defaults changed. Stationary encoder trials do not prove holding against chassis motion or gear slip.\n").toString();
    }
}
