package org.firstinspires.ftc.teamcode.methods;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/** Hardware-independent, nonblocking tuning sequence. Times are monotonic seconds. */
public final class FlywheelAutoTune {
    public enum Stage { IDLE, CHARACTERIZE, TRIM, SEARCH, REPEAT, VALIDATE, COMPLETE, ABORTED }
    private static final double[] CANDIDATE_P = {0, .002, .004, .008, .016, .032};
    private static final double[] CANDIDATE_I = {0, .01, .03, .06};
    private final FlywheelIntegralControl integral = new FlywheelIntegralControl();
    private boolean integralComparison;
    private boolean combined;
    private boolean positionFeedback, feedbackReady;
    private final FlywheelFeedback feedback = new FlywheelFeedback();
    private double controlVelocity = Double.NaN;
    private double[] pScores;
    private int[] pCounts;
    private boolean[] pRejected;
    private double kI, peakIntegralVolts;

    // Sized in start() to the larger of this profile's P list and the I list.
    private double[] candidateScores = new double[CANDIDATE_P.length];
    private int[] candidateCounts = new int[CANDIDATE_P.length];
    private boolean[] rejectedCandidates = new boolean[CANDIDATE_P.length];
    /**
     * Closed-loop feedforward trim. The open-loop characterization fits volts against a speed the
     * wheel has not quite reached (it creeps for ~6 s), so the fit asks for too much voltage: run
     * 1796849031540 ran 22-35 ticks/s fast with P=0 and its integral settled at -0.06..-0.26 V.
     * TRIM holds each trim speed with these PI gains, then refits KS/KV through the measured
     * steady volts, so the P search scores tracking and recovery instead of hiding feedforward bias.
     */
    static final double TRIM_KP = .016, TRIM_KI = .03;
    static final double TRIM_SETTLE_SECONDS = 5, TRIM_WINDOW_SECONDS = 3, TRIM_MAX_MEAN_ERROR = 10;
    /** Step-response score weights on the 60 ms position slope at ~125 ms and ~250 ms after a target step. */
    static final double RECOVERY_WEIGHT_125 = .2, RECOVERY_WEIGHT_250 = .1;
    /** Speeds and limits for one mechanism. Search must have 3 targets, validation 6. */
    public static final class Profile {
        public final String name;
        final double[] searchTargets, validationTargets;
        public final double fitMinVelocity, fineStepVelocity, characterizeTopVelocity, speedCeiling;
        final double combinedSeconds, singleSeconds;
        /** First characterization voltage. */
        public double startVolts = 4;
        /** Steady-sample limits: speed SD <= max(floor, fraction*speed), drift likewise. */
        public double sdFloor = 20, sdFraction = .03, driftFloor = 10, driftFraction = .01;
        /** Seconds to wait before sampling: each characterization voltage, and each validation speed. */
        public double characterizeSettleSeconds = 5, validateSettleSeconds = 3;
        /** Validation passes when every window's peak error is at or below this. */
        public double validationPeak = 10;
        /**
         * Ignore speed wobble: no steadiness retry/abort during characterization (the 2 s mean is
         * still fitted), and validation judges each window's MEAN error against validationMean.
         */
        public boolean ignoreWobble;
        /**
         * Feed the controller the raw SDK velocity instead of the position estimate, to match a
         * production class that uses raw getVelocity() (Transfer does). Scoring stays on position200.
         */
        public boolean controlRaw;
        /** P candidates, lowest first (any number). */
        double[] candidateP = CANDIDATE_P.clone();
        /** Closed-loop feedforward trim speeds (see TRIM_KP), or null to keep the open-loop fit. */
        double[] trimTargets;
        public double validationMean = 25;
        public Profile(String name, double[] searchTargets, double[] validationTargets, double fitMinVelocity,
                       double fineStepVelocity, double characterizeTopVelocity, double speedCeiling,
                       double combinedSeconds, double singleSeconds) {
            if (searchTargets.length != 3 || validationTargets.length != 6)
                throw new IllegalArgumentException("Profile needs 3 search and 6 validation targets");
            this.name = name;
            this.searchTargets = searchTargets.clone(); this.validationTargets = validationTargets.clone();
            this.fitMinVelocity = fitMinVelocity; this.fineStepVelocity = fineStepVelocity;
            this.characterizeTopVelocity = characterizeTopVelocity; this.speedCeiling = speedCeiling;
            this.combinedSeconds = combinedSeconds; this.singleSeconds = singleSeconds;
        }
        public double[] searchTargets() { return searchTargets.clone(); }
        public int candidatePCount() { return candidateP.length; }
    }
    /**
     * Flywheel, wide range for waypoint freedom (two-wheel rebuild). KS/KV are fitted from 1100 to
     * about 1850 ticks/s and validated at 1200 / 1500 / 1750, so any waypoint speed in 1200-1750 is
     * covered. The P/I search keeps ~70 ticks/s steps (about one ball's dip) around the middle; the
     * volts-based gains do not depend on speed. Was 1337/1407/1477, fit 1200-1550.
     */
    public static final Profile FLYWHEEL = new Profile("flywheel", new double[]{1430, 1500, 1570},
            new double[]{1200, 1500, 1750, 1500, 1200, 1750}, 1100, 1000, 1850, 2000, 1200, 600);
    /** Transfer (LaunchMech) around its 1500 ticks/s production setpoint (SynchronizedFeed.TRANSFER_TARGET). */
    public static final Profile TRANSFER = new Profile("transfer", new double[]{1360, 1500, 1640},
            new double[]{1360, 1500, 1640, 1500, 1360, 1640}, 1100, 1000, 1700, 2600, 900, 600);
    static {
        // Two-wheel hooded flywheel (run 1796686048670): almost no friction, so it creeps toward its
        // final speed for up to ~6 s after a voltage change. One sample drifted 11.7 of a 14 ticks/s
        // limit and one needed a retry. Wait longer before sampling and allow 15 ticks/s of drift.
        FLYWHEEL.characterizeSettleSeconds = 7;
        // Chain retune (run 1796849031540): .032, the largest P, still won and its score was still
        // falling (10.4 -> 7.3 from .016 to .032). .002/.004 never beat P=0. Search wider and finer.
        FLYWHEEL.candidateP = new double[]{0, .016, .024, .032, .048, .064, .096};
        FLYWHEEL.trimTargets = new double[]{1200, 1430, 1570, 1750};
        FLYWHEEL.validateSettleSeconds = 5;
        FLYWHEEL.driftFloor = 15;
        // The intake noodles rub printed parts on purpose, so transfer speed wobbles about once
        // per turn (about +/-70 ticks/s on the 200 ms estimate at 4 V). Start above the slow,
        // lumpy range and judge steadiness and validation more loosely than the flywheel.
        TRANSFER.startVolts = 6;
        TRANSFER.sdFloor = 80; TRANSFER.sdFraction = .08;
        TRANSFER.driftFloor = 25; TRANSFER.driftFraction = .02;
        TRANSFER.validationPeak = 100;
        TRANSFER.ignoreWobble = true;   // team decision: keep moving, wobble is expected
        TRANSFER.controlRaw = true;     // Transfer.update() uses raw fWheel.getVelocity() for its P term
        // Against noodle drag the largest flywheel candidate (.032) tends to win, so search higher.
        TRANSFER.candidateP = new double[]{0, .004, .008, .016, .032, .064};
    }
    private Profile profile = FLYWHEEL;
    /**
     * KS/KV are fitted only from characterization points at shooting speeds, so a curved
     * volts-vs-speed relationship cannot be averaged in from low-speed (4-6 V) points.
     * The report still prints the all-points fit beside it for comparison.
     */
    // Fit band start and fine-step speed live in the Profile (flywheel: 1200 and 1100 ticks/s).
    private static final double COARSE_STEP_VOLTS = .5, FINE_STEP_VOLTS = .25;
    private static final int MIN_FIT_POINTS = 4;
    private final List<Trial> trials = new ArrayList<>();
    private final List<double[]> points = new ArrayList<>();
    private final List<double[]> trimPoints = new ArrayList<>();
    private double openKS = Double.NaN, openKV = Double.NaN, trimR2 = Double.NaN, trimRms = Double.NaN;
    private String trimNote;
    private Stage stage = Stage.IDLE;
    private String message = "Ready for a fresh tune";
    private double kS, kV, kP, target, testVolts, requestedVolts, power;
    private double started, trialStarted, previousTime, stableSince = Double.NaN;
    private double settledSeconds = Double.NaN, maxLoopSeconds;
    private double reverseSince = Double.NaN, stallSince = Double.NaN;
    private double fitR2 = Double.NaN, fitRms = Double.NaN, unclampedKS = Double.NaN;
    /** A straight-line KS this far below zero is treated as noise around zero, not a bad fit. */
    static final double KS_NOISE_FLOOR = -.5;
    private double fullKS = Double.NaN, fullKV = Double.NaN, fitMinVelocity = Double.NaN, fitMaxVelocity = Double.NaN;
    private int fitPoints;
    private double bestGain, bestScore = Double.POSITIVE_INFINITY;
    private int candidateIndex;
    private boolean recoveryStep;
    private double stepSampleSeconds, rawError125, fastError125, slowError125;
    private double rawError250, fastError250, slowError250, stepSample250Seconds;
    private Stats fastStats = new Stats(), slowStats = new Stats();
    private int index, retries;
    private boolean validationPassed;
    private Stats stats = new Stats();

    /** Choose the mechanism profile before starting. Ignored while a run is active. */
    public void setProfile(Profile next) {
        if (!active() && next != null) profile = next;
    }
    public Profile profile() { return profile; }

    public void start(double now) {
        positionFeedback = feedbackReady = false;
        feedback.reset();
        controlVelocity = Double.NaN;
        combined = false;
        pScores = null; pCounts = null; pRejected = null;
        trials.clear();
        points.clear();
        trimPoints.clear();
        openKS = openKV = trimR2 = trimRms = Double.NaN;
        trimNote = null;
        int slots = Math.max(profile.candidateP.length, CANDIDATE_I.length);
        candidateScores = new double[slots];
        candidateCounts = new int[slots];
        rejectedCandidates = new boolean[slots];
        kS = kV = kP = target = requestedVolts = power = 0;
        bestGain = 0;
        integralComparison = false;
        kI = peakIntegralVolts = 0;
        integral.reset();
        bestScore = Double.POSITIVE_INFINITY;
        fitR2 = fitRms = unclampedKS = Double.NaN;
        fullKS = fullKV = fitMinVelocity = fitMaxVelocity = Double.NaN;
        fitPoints = 0;
        java.util.Arrays.fill(candidateScores, 0);
        java.util.Arrays.fill(candidateCounts, 0);
        java.util.Arrays.fill(rejectedCandidates, false);
        recoveryStep = false;
        validationPassed = false;
        reverseSince = stallSince = Double.NaN;
        started = previousTime = now;
        stage = Stage.CHARACTERIZE;
        testVolts = profile.startVolts;
        index = retries = 0;
        beginTrial(now);
    }

    /** One run: fresh feedforward/P search, then KI search using its winners, then final validation. */
    public void startCombined(double now) {
        start(now);
        combined = true;
    }

    /** Production-equivalent position feedback with the same fast recovery selector. */
    public void startCombinedPosition(double now) {
        startCombined(now);
        positionFeedback = true;
    }

    public void updatePosition(double now, double positionTime, int position, double sdkVelocity,
                               double sign, double battery, double velocity60, double velocity100) {
        if (!active()) return;
        if (!Double.isFinite(now) || !Double.isFinite(positionTime) || !Double.isFinite(sdkVelocity)
                || Math.abs(sign) != 1 || !Double.isFinite(battery) || battery <= 0) {
            abort("Invalid position feedback input, encoder sign or battery");
            return;
        }
        feedback.update(positionTime, position, sdkVelocity, sign);
        if (!Double.isFinite(feedback.smooth())) {
            if (feedbackReady || !Double.isFinite(sdkVelocity) || !Double.isFinite(positionTime)) {
                abort("Position feedback lost: inspect timing, encoder and sample history");
            } else {
                power = requestedVolts = 0;
                integral.reset();
                previousTime = now;
                if (now - started > 1) abort("Position feedback did not initialize");
            }
            return;
        }
        feedbackReady = true;
        update(now, feedback.smooth(), battery, velocity60, velocity100);
    }

    /** P-only position-feedback run: fresh KS/KV fit, P search and validation, no KI search. */
    public void startPosition(double now) {
        start(now);
        positionFeedback = true;
    }

    /** Standalone PI comparison with an explicitly supplied baseline. */
    public void startIntegralComparison(double now, double baselineKS, double baselineKV, double baselineKP) {
        start(now);
        if (!Double.isFinite(baselineKS) || baselineKS < 0 || !Double.isFinite(baselineKV)
                || baselineKV <= 0 || !Double.isFinite(baselineKP) || baselineKP < 0) {
            abort("Invalid PI comparison baseline");
            return;
        }
        integralComparison = true;
        kS = baselineKS; kV = baselineKV; kP = baselineKP;
        testVolts = 0;
        stage = Stage.SEARCH;
        configureComparison();
        beginTrial(now);
    }

    private double[] candidateGains() { return integralComparison ? CANDIDATE_I : profile.candidateP; }

    public boolean active() {
        return stage == Stage.CHARACTERIZE || stage == Stage.TRIM || stage == Stage.SEARCH
                || stage == Stage.REPEAT || stage == Stage.VALIDATE;
    }

    public void abort(String reason) {
        stage = Stage.ABORTED;
        message = reason;
        power = requestedVolts = 0;
        validationPassed = false;
        integral.reset();
    }

    /** Input velocity and battery describe this loop; power is the previous loop's command. */
    public void update(double now, double velocity, double battery,
                       double positionVelocity60, double positionVelocity100) {
        if (!active()) return;
        double dt = now - previousTime;
        previousTime = now;
        if (!Double.isFinite(now) || dt <= 0 || dt > .25) {
            abort("Loop timing invalid or gap >250 ms; retry with normal loop workload");
            return;
        }
        if (!Double.isFinite(velocity) || !Double.isFinite(battery) || battery <= 0) {
            abort("Invalid velocity or battery reading");
            return;
        }
        double fastVelocity = positionFeedback ? feedback.fast() : velocity;
        double limit = combined ? profile.combinedSeconds : profile.singleSeconds;
        if (now - started > limit || fastVelocity > profile.speedCeiling) {
            abort(String.format(Locale.US, "Run exceeded %.0f minutes or %.0f ticks/s speed ceiling",
                    limit / 60, profile.speedCeiling));
            return;
        }
        reverseSince = fastVelocity < -30 ? (Double.isNaN(reverseSince) ? now : reverseSince) : Double.NaN;
        stallSince = power >= .25 && Math.abs(fastVelocity) < 15
                ? (Double.isNaN(stallSince) ? now : stallSince) : Double.NaN;
        if (now - reverseSince > .2 || now - stallSince > 1.5) {
            abort("Encoder reversal or stalled wheel; check direction and mechanism");
            return;
        }
        maxLoopSeconds = Math.max(maxLoopSeconds, dt);
        double elapsed = now - trialStarted;
        boolean characterizing = stage == Stage.CHARACTERIZE;
        boolean saturated = power >= .98 || (!characterizing && requestedVolts <= 0);
        double error = target - velocity;
        if (recoveryStep && elapsed >= .125 && Double.isNaN(stepSampleSeconds)) {
            stepSampleSeconds = elapsed;
            rawError125 = error;
            fastError125 = target - positionVelocity60;
            slowError125 = target - positionVelocity100;
        }
        if (recoveryStep && elapsed >= .250 && Double.isNaN(stepSample250Seconds)) {
            stepSample250Seconds = elapsed;
            rawError250 = error;
            fastError250 = target - positionVelocity60;
            slowError250 = target - positionVelocity100;
        }
        if (!characterizing && Math.abs(error) <= 10) {
            if (Double.isNaN(stableSince)) stableSince = now;
            if (Double.isNaN(settledSeconds) && now - stableSince >= .25)
                settledSeconds = stableSince - trialStarted;
        } else stableSince = Double.NaN;
        boolean trimming = stage == Stage.TRIM;
        double settle = characterizing ? profile.characterizeSettleSeconds
                : trimming ? TRIM_SETTLE_SECONDS
                : stage == Stage.VALIDATE ? profile.validateSettleSeconds : 3;
        double window = characterizing ? 2 : trimming ? TRIM_WINDOW_SECONDS
                : stage == Stage.VALIDATE ? 10 : integralComparison ? 5 : 3;
        if (elapsed >= settle) {
            peakIntegralVolts = Math.max(peakIntegralVolts, Math.abs(integral.integralVolts()));
            // Brief timing gaps may leave too few points in a short estimator window.
            // Preserve NaNs in the log and disclose coverage instead of filling with raw data.
            if (Double.isFinite(positionVelocity60))
                fastStats.add(positionVelocity60, target - positionVelocity60, power * battery,
                        saturated, elapsed < settle + window / 2);
            if (Double.isFinite(positionVelocity100))
                slowStats.add(positionVelocity100, target - positionVelocity100, power * battery,
                        saturated, elapsed < settle + window / 2);
            // Score the selected feedback signal; POSITION_200MS scores do not establish instantaneous peaks.
            stats.add(velocity, error, power * battery, saturated, elapsed < settle + window / 2);
        }
        if (elapsed >= settle + window) {
            if (stats.count < 50 || maxLoopSeconds > .1) {
                abort("Insufficient samples or loop gap >100 ms; tune under consistent loop timing");
                return;
            }
            if (fastStats.count < 50 || slowStats.count < 50
                    || fastStats.count < stats.count * .9 || slowStats.count < stats.count * .9) {
                abort("Position estimate coverage below 90% or 50 samples; inspect timestamps/position log");
                return;
            }
            finishTrial(now);
        }
        if (!active()) return;
        controlVelocity = !positionFeedback ? velocity
                : profile.controlRaw ? feedback.fast() : feedback.controlVelocity(target);
        requestedVolts = stage == Stage.CHARACTERIZE ? testVolts
                : stage == Stage.TRIM ? integral.volts(target, controlVelocity, dt, battery, kS, kV, TRIM_KP, TRIM_KI)
                : integralComparison ? integral.volts(target, controlVelocity, dt, battery, kS, kV, kP, kI)
                : FlywheelVelocityControl.volts(target, controlVelocity, kS, kV, kP);
        power = FlywheelVelocityControl.power(requestedVolts, battery);
    }

    private void beginTrial(double now) {
        trialStarted = now;
        stableSince = settledSeconds = Double.NaN;
        maxLoopSeconds = 0;
        stats = new Stats();
        peakIntegralVolts = 0;
        fastStats = new Stats(); slowStats = new Stats();
        stepSampleSeconds = rawError125 = fastError125 = slowError125 = Double.NaN;
        stepSample250Seconds = rawError250 = fastError250 = slowError250 = Double.NaN;
        message = stage == Stage.CHARACTERIZE
                ? String.format(Locale.US, "Voltage %.2f V: settle %.0fs, sample 2s", testVolts, profile.characterizeSettleSeconds)
                : String.format(Locale.US, "%s %s: target %.0f, P %.6f, I %.4f", comparison(), stage, target, kP, kI);
    }

    private void finishTrial(double now) {
        Trial trial = new Trial(stage, target, testVolts, kP, stats, settledSeconds, maxLoopSeconds,
                fastStats, slowStats, recoveryStep, stepSampleSeconds, rawError125, fastError125, slowError125,
                stepSample250Seconds, rawError250, fastError250, slowError250,
                kI, integral.integralVolts(), peakIntegralVolts, integralComparison);
        trials.add(trial);
        if (stage == Stage.CHARACTERIZE) {
            // No battery or voltage cap: step up until the motor hits full power. A full-power
            // sample is not a real volts/speed point, so stop there and fit what was measured.
            if (trial.saturationFraction > 0) {
                if (fit()) beginTrimOrSearch(now);
                return;
            }
            if (!profile.ignoreWobble && (trial.speedSd > Math.max(profile.sdFloor, profile.sdFraction * trial.meanVelocity)
                    || stats.drift() > Math.max(profile.driftFloor, profile.driftFraction * trial.meanVelocity))) {
                if (retries++ < 1) {
                    beginTrial(now);
                    message = "Unsteady voltage sample; retrying once at the same voltage";
                } else abort("Voltage sample remained unstable; inspect raw log before tuning feedback");
                return;
            }
            retries = 0;
            points.add(new double[]{trial.meanVelocity, stats.volts / stats.count});
            if (trial.meanVelocity >= profile.characterizeTopVelocity && points.size() >= 5 && bandPoints() >= MIN_FIT_POINTS) {
                if (fit()) beginTrimOrSearch(now);
                return;
            } else {
                testVolts += trial.meanVelocity >= profile.fineStepVelocity ? FINE_STEP_VOLTS : COARSE_STEP_VOLTS;
            }
        } else if (stage == Stage.TRIM) {
            if (trial.saturationFraction == 0 && Math.abs(trial.meanError) <= TRIM_MAX_MEAN_ERROR)
                trimPoints.add(new double[]{trial.meanVelocity, stats.volts / stats.count});
            index++;
            if (index == profile.trimTargets.length) {
                applyTrim();
                beginSearch(now);
                return;
            }
            target = profile.trimTargets[index];
        } else if (stage == Stage.SEARCH || stage == Stage.REPEAT) {
            // Compare the same six windows per gain using the selected feedback signal.
            // Step recovery is judged on the 60 ms position slope, which responds to the gain;
            // the 200 ms feedback signal mostly measures its own averaging lag at 125 ms.
            double recovery125 = Double.isFinite(fastError125) ? fastError125 : rawError125;
            double recovery250 = Double.isFinite(fastError250) ? fastError250 : rawError250;
            double recoveryPenalty = recoveryStep ? RECOVERY_WEIGHT_125 * Math.abs(recovery125)
                    + RECOVERY_WEIGHT_250 * Math.abs(recovery250) : 0;
            double score = trial.rmsError + .05 * trial.peakError + recoveryPenalty
                    + (integralComparison ? Math.abs(trial.meanError) : 0);
            boolean badRecoveryTiming = recoveryStep && (!Double.isFinite(stepSampleSeconds)
                    || stepSampleSeconds > .150);
            rejectedCandidates[candidateIndex] |= trial.saturationFraction > .02
                    || (!profile.ignoreWobble && trial.peakError > 150) || badRecoveryTiming || !Double.isFinite(score);
            candidateScores[candidateIndex] += score;
            candidateCounts[candidateIndex]++;
            index++;
            if (index == candidateGains().length * profile.searchTargets.length) {
                index = 0;
                if (stage == Stage.SEARCH) stage = Stage.REPEAT;
                else {
                    for (int i = 0; i < candidateGains().length; i++) {
                        double average = candidateScores[i] / candidateCounts[i];
                        // Prefer the lower P when scores differ by less than 0.5 ticks/s.
                        if (!rejectedCandidates[i] && candidateCounts[i] == 6 && average < bestScore - .5) {
                            bestScore = average;
                            bestGain = candidateGains()[i];
                        }
                    }
                    if (!Double.isFinite(bestScore)) {
                        abort("No candidate completed six usable comparisons; inspect timing and report");
                        return;
                    }
                    if (combined && !integralComparison) {
                        kP = bestGain;
                        beginIntegralSearch(now);
                        return;
                    }
                    stage = Stage.VALIDATE;
                    if (integralComparison) kI = bestGain; else kP = bestGain;
                    integral.reset();
                    target = profile.validationTargets[0];
                    recoveryStep = false;
                    validationPassed = true;
                }
            }
            if (stage != Stage.VALIDATE) configureComparison();
        } else {
            validationPassed &= (profile.ignoreWobble ? Math.abs(trial.meanError) <= profile.validationMean
                    : trial.peakError <= profile.validationPeak) && trial.saturationFraction == 0;
            index++;
            if (index == profile.validationTargets.length) {
                stage = Stage.COMPLETE;
                message = "COMPARISON COMPLETE; " + (positionFeedback ? "position200" : "raw") + (profile.ignoreWobble
                        ? String.format(Locale.US, " mean +/-%.0f ", profile.validationMean)
                        : String.format(Locale.US, " +/-%.0f ", profile.validationPeak)) + (validationPassed ? "PASS" : "NOT MET")
                        + "; inspect position estimates and step response before applying gains";
                power = requestedVolts = 0;
                integral.reset();
                return;
            }
            target = profile.validationTargets[index];
            recoveryStep = true;
        }
        beginTrial(now);
    }

    /** Characterization fitted: trim the feedforward closed-loop if the profile asks, else search. */
    private void beginTrimOrSearch(double now) {
        openKS = kS; openKV = kV;
        if (profile.trimTargets == null || profile.trimTargets.length < 2) { beginSearch(now); return; }
        stage = Stage.TRIM;
        testVolts = 0;
        index = 0;
        kP = TRIM_KP; kI = TRIM_KI;
        integral.reset();
        target = profile.trimTargets[0];
        recoveryStep = false;
        beginTrial(now);
    }

    /** Refit KS/KV through the closed-loop steady volts; keep the open-loop fit if the trim looks wrong. */
    private void applyTrim() {
        if (trimPoints.size() < Math.max(2, profile.trimTargets.length - 1)) {
            trimNote = String.format(Locale.US, "Trim kept open-loop fit: only %d of %d trim holds were steady and unsaturated.",
                    trimPoints.size(), profile.trimTargets.length);
            return;
        }
        double[] t = line(trimPoints, Double.NEGATIVE_INFINITY);
        double s = t[0], v = t[1], r2 = t[2], rms = t[3];
        if (Double.isFinite(s) && s < 0 && s >= KS_NOISE_FLOOR) {
            double[] origin = lineThroughZero(trimPoints, Double.NEGATIVE_INFINITY);
            s = 0; v = origin[0]; r2 = origin[1]; rms = origin[2];
        }
        boolean sane = Double.isFinite(s) && Double.isFinite(v) && s >= 0 && s <= 12 && v > 0 && v <= .1
                && Double.isFinite(r2) && r2 >= .98 && rms <= .15;
        for (double speed : profile.searchTargets)
            sane &= Math.abs((s + v * speed) - (openKS + openKV * speed)) <= 1;
        if (!sane) {
            trimNote = String.format(Locale.US, "Trim kept open-loop fit: refit KS=%.4f KV=%.7f R2=%.4f RMS=%.3f V failed sanity checks.",
                    s, v, r2, rms);
            return;
        }
        kS = s; kV = v; trimR2 = r2; trimRms = rms;
        trimNote = String.format(Locale.US, "Closed-loop trim USED: KS %.4f -> %.4f, KV %.7f -> %.7f (R2=%.5f RMS=%.4f V, %d holds).",
                openKS, kS, openKV, kV, r2, rms, trimPoints.size());
    }

    /** Characterization finished and fitted: start the gain search. */
    private void beginSearch(double now) {
        stage = Stage.SEARCH;
        testVolts = 0;
        kI = 0;
        integral.reset();
        index = 0;
        configureComparison();
        beginTrial(now);
    }

    private void beginIntegralSearch(double now) {
        // Preserve the fit, winning P, trial history and original run clock across the handoff.
        pScores = candidateScores.clone();
        pCounts = candidateCounts.clone();
        pRejected = rejectedCandidates.clone();
        java.util.Arrays.fill(candidateScores, 0);
        java.util.Arrays.fill(candidateCounts, 0);
        java.util.Arrays.fill(rejectedCandidates, false);
        bestScore = Double.POSITIVE_INFINITY;
        bestGain = 0;
        integralComparison = true;
        kI = 0;
        integral.reset();
        index = 0;
        stage = Stage.SEARCH;
        configureComparison();
        beginTrial(now);
    }

    private void configureComparison() {
        int speedIndex = index % profile.searchTargets.length;
        candidateIndex = stage == Stage.SEARCH ? index / profile.searchTargets.length
                : candidateGains().length - 1 - index / profile.searchTargets.length;
        if (integralComparison) kI = candidateGains()[candidateIndex]; else kP = candidateGains()[candidateIndex];
        if (speedIndex == 0) integral.reset(); // Fresh state per candidate/pass; retain trim across same-gain steps.
        target = profile.searchTargets[stage == Stage.SEARCH ? speedIndex : profile.searchTargets.length - 1 - speedIndex];
        recoveryStep = speedIndex > 0; // Only compare target steps while holding the same P.
    }

    private int bandPoints() {
        int n = 0;
        for (double[] point : points) if (point[0] >= profile.fitMinVelocity) n++;
        return n;
    }

    /** Least squares volts = kV * velocity (KS held at 0) over points at or above minVelocity: {kV, R2, RMS}. */
    private double[] lineThroughZero(double minVelocity) { return lineThroughZero(points, minVelocity); }

    private static double[] lineThroughZero(List<double[]> points, double minVelocity) {
        double xx = 0, xy = 0, sy = 0; int n = 0;
        for (double[] point : points) {
            if (point[0] < minVelocity) continue;
            xx += point[0] * point[0]; xy += point[0] * point[1]; sy += point[1]; n++;
        }
        double v = xy / xx, my = sy / n, residual = 0, yy = 0;
        for (double[] point : points) {
            if (point[0] < minVelocity) continue;
            double error = point[1] - v * point[0];
            residual += error * error; yy += (point[1] - my) * (point[1] - my);
        }
        return new double[]{v, 1 - residual / yy, Math.sqrt(residual / n)};
    }

    /** Least squares volts = kS + kV * velocity over points at or above minVelocity: {kS, kV, R2, RMS, n, min, max}. */
    private double[] line(double minVelocity) { return line(points, minVelocity); }

    private static double[] line(List<double[]> points, double minVelocity) {
        double sx = 0, sy = 0, min = Double.POSITIVE_INFINITY, max = Double.NEGATIVE_INFINITY;
        int n = 0;
        for (double[] point : points) {
            if (point[0] < minVelocity) continue;
            sx += point[0]; sy += point[1]; n++;
            min = Math.min(min, point[0]); max = Math.max(max, point[0]);
        }
        if (n < 2) return new double[]{Double.NaN, Double.NaN, Double.NaN, Double.NaN, n, min, max};
        double mx = sx / n, my = sy / n, xx = 0, xy = 0, yy = 0;
        for (double[] point : points) {
            if (point[0] < minVelocity) continue;
            double x = point[0] - mx, y = point[1] - my;
            xx += x * x; xy += x * y; yy += y * y;
        }
        double v = xy / xx, s = my - v * mx, residual = 0;
        for (double[] point : points) {
            if (point[0] < minVelocity) continue;
            double error = point[1] - s - v * point[0];
            residual += error * error;
        }
        return new double[]{s, v, 1 - residual / yy, Math.sqrt(residual / n), n, min, max};
    }

    private boolean fit() {
        double[] full = line(Double.NEGATIVE_INFINITY);
        fullKS = full[0]; fullKV = full[1];
        double[] band = line(profile.fitMinVelocity);
        kS = band[0]; kV = band[1]; fitR2 = band[2]; fitRms = band[3];
        fitPoints = (int) band[4]; fitMinVelocity = band[5]; fitMaxVelocity = band[6];
        // A nearly frictionless wheel (KS ~ 0) can fit slightly below zero from measurement noise.
        // The controller refuses KS < 0, so hold KS at 0 and refit KV through zero over the same band.
        unclampedKS = Double.NaN;
        if (Double.isFinite(kS) && kS < 0 && kS >= KS_NOISE_FLOOR) {
            double[] origin = lineThroughZero(profile.fitMinVelocity);
            unclampedKS = kS;
            kS = 0; kV = origin[0]; fitR2 = origin[1]; fitRms = origin[2];
        }
        if (fitPoints < MIN_FIT_POINTS || fitMinVelocity > profile.searchTargets[0]
                || fitMaxVelocity < profile.searchTargets[profile.searchTargets.length - 1]
                || fitMaxVelocity - fitMinVelocity < 200 || !Double.isFinite(kS)
                || !Double.isFinite(kV) || kS < 0 || kS > 12 || kV <= 0 || kV > .1
                || !Double.isFinite(fitR2) || fitR2 < .95 || fitRms > .3) {
            abort("Feedforward fit rejected: shooting-band points, range, physical gains, R2 or residual failed");
            return false;
        }
        return true;
    }

    public Stage stage() { return stage; }
    public String comparison() { return integralComparison ? "KI" : "PVS"; }
    public double measuredVelocity() { return feedback.smooth(); }
    public double controlVelocity() { return controlVelocity; }
    public double feedbackAgeSeconds() { return feedback.centerAgeSeconds(); }
    public boolean fastRecovery() { return feedback.recovering(); }
    public String message() { return message; }
    public double target() { return target; }
    public double testVolts() { return testVolts; }
    public double requestedVolts() { return requestedVolts; }
    public double power() { return power; }
    public double kS() { return kS; }
    /** Diagnostic only: the old straight-line fit through every characterization point. */
    public double fullRangeKS() { return fullKS; }
    public double fullRangeKV() { return fullKV; }
    public double kV() { return kV; }
    public double kP() { return kP; }
    public double kI() { return kI; }
    public double integralVolts() { return integral.integralVolts(); }
    public boolean passed() { return stage == Stage.COMPLETE && validationPassed; }
    public List<Trial> trials() { return Collections.unmodifiableList(trials); }

    public String report() {
        StringBuilder out = new StringBuilder();
        out.append("Mechanism profile: ").append(profile.name).append(String.format(Locale.US,
                " (targets %.0f/%.0f/%.0f ticks/s)%n", profile.searchTargets[0], profile.searchTargets[1], profile.searchTargets[2]));
        out.append(String.format(Locale.US, "Start %.2f V; steady sample SD <= max(%.0f, %.0f%%), drift <= max(%.0f, %.0f%%); validation peak <= %.0f ticks/s.%n",
                profile.startVolts, profile.sdFloor, profile.sdFraction * 100, profile.driftFloor,
                profile.driftFraction * 100, profile.validationPeak));
        if (profile.controlRaw) out.append("Controller input is raw SDK velocity, like production; scoring uses position200.\n");
        if (profile.ignoreWobble) out.append(String.format(Locale.US,
                "WOBBLE IGNORED: steadiness not checked, no 150 ticks/s peak rejection in the P search; validation uses mean error <= %.0f ticks/s. Speed SD is still logged.%n",
                profile.validationMean));
        out.append("Flywheel measurement comparison ").append(combined ? "v4 combined" : "v3")
                .append(positionFeedback ? "; feedback=POSITION_200MS; fast SDK feedback during transients.\n"
                        : "; feedback=RAW; position slopes are diagnostic only.\n");
        if (positionFeedback) out.append("All primary scoring/error/settling columns measure position-derived velocity, NOT raw SDK velocity.\n"
                + "200ms averaging reduces short dips; a smooth +/-10 pass is not instantaneous accuracy.\n");
        out.append(combined ? "Combined PVS -> KI: fresh KS/KV fit and P search; winners passed directly to KI search.\n"
                : integralComparison ? "PI comparison: reuses baseline KS/KV/KP, no fresh fit.\n"
                : "P comparison: fresh feedforward fit.\n");
        out.append(Double.isInfinite(FlywheelIntegralControl.MAX_INTEGRAL_VOLTS)
                ? "Integral: no fixed limit; integrates only inside +/-50 ticks/s; never pushes output past 0 V or battery.\n"
                : String.format(Locale.US, "Integral limit +/-%.2f V; integrates only inside +/-50 ticks/s; conditional anti-windup.%n",
                        FlywheelIntegralControl.MAX_INTEGRAL_VOLTS));
        out.append("Integral resets on stop/restart, candidate/pass changes and target jumps over 50 ticks/s.\n");
        out.append(message).append('\n');
        out.append(String.format(Locale.US, "KS=%.7f KV=%.9f KP=%.7f KI=%.7f\nFit R2=%.5f RMS=%.5f V\n",
                kS, kV, kP, kI, fitR2, fitRms));
        if (trimNote != null) {
            out.append(trimNote).append('\n');
            out.append(String.format(Locale.US, "Open-loop characterization fit: KS=%.7f KV=%.9f. Trim holds used KP=%.3f KI=%.3f.%n",
                    openKS, openKV, TRIM_KP, TRIM_KI));
            out.append("trim_velocity,steady_V,open_loop_predicted_V,final_predicted_V\n");
            for (double[] point : trimPoints)
                out.append(String.format(Locale.US, "%.1f,%.4f,%.4f,%.4f%n", point[0], point[1],
                        openKS + openKV * point[0], kS + kV * point[0]));
        }
        if (Double.isFinite(unclampedKS))
            out.append(String.format(Locale.US, "Straight-line KS came out %.3f V (noise around zero); held KS at 0 and refitted KV through zero.%n",
                    unclampedKS));
        if (fitPoints > 0) {
            out.append(String.format(Locale.US, "KS/KV fitted from %d characterization points >= %.0f ticks/s (%.0f..%.0f); "
                    + "steps %.2f V below %.0f ticks/s, %.2f V above.%n", fitPoints, profile.fitMinVelocity,
                    fitMinVelocity, fitMaxVelocity, COARSE_STEP_VOLTS, profile.fineStepVelocity, FINE_STEP_VOLTS));
            out.append(String.format(Locale.US, "Diagnostic all-points fit (not used): KS=%.7f KV=%.9f.%n", fullKS, fullKV));
            out.append("predicted_V_at,shooting_band_fit,all_points_fit,difference\n");
            double[] at = {profile.searchTargets[0], profile.searchTargets[1], profile.searchTargets[2],
                    profile.characterizeTopVelocity};
            // Open-loop band fit, before any closed-loop trim replaced KS/KV.
            double bandKS = Double.isFinite(openKS) ? openKS : kS, bandKV = Double.isFinite(openKV) ? openKV : kV;
            for (double v : at)
                out.append(String.format(Locale.US, "%.0f,%.3f,%.3f,%.3f%n", v, bandKS + bandKV * v,
                        fullKS + fullKV * v, bandKS + bandKV * v - fullKS - fullKV * v));
        }
        out.append("Raw ticks/s; steady windows exclude settling. Settling = first 0.25s within +/-10; NaN = never.\n");
        out.append("Characterization target/error/within10 columns are not tracking scores; use speed_SD and fit residual.\n");
        out.append("Position slopes use trailing 60/100 ms windows; smoothing delay may hide short dips. Neither proves instantaneous +/-10.\n");
        out.append("Each gain: three speeds twice, second pass reverses gain/speed order. Score = raw RMS + .05*peak + .2*abs(pos60 error at ~125ms) + .1*abs(pos60 error at ~250ms) on same-gain target steps.\n");
        if (integralComparison) out.append("PI score additionally penalizes absolute mean raw error; baseline is Ki=0.\n");
        out.append("Lower searched gain wins near-ties (<0.5 score). Step samples after 150 ms reject candidate; actual sample times are logged.\n");
        out.append("Target-step responses are not ball-impact recovery tests. 125ms shot readiness remains unverified.\n");
        if (pScores != null) {
            out.append("candidate_P,windows,average_score,rejected\n");
            for (int i = 0; i < profile.candidateP.length; i++) out.append(String.format(Locale.US, "%.6f,%d,%.5f,%b\n",
                    profile.candidateP[i], pCounts[i], pCounts[i] == 0 ? Double.NaN : pScores[i] / pCounts[i], pRejected[i]));
        }
        out.append(integralComparison ? "candidate_I,windows,average_score,rejected\n" : "candidate_P,windows,average_score,rejected\n");
        for (int i = 0; i < candidateGains().length; i++) out.append(String.format(Locale.US, "%.6f,%d,%.5f,%b\n",
                candidateGains()[i], candidateCounts[i], candidateCounts[i] == 0 ? Double.NaN
                        : candidateScores[i] / candidateCounts[i], rejectedCandidates[i]));
        out.append("stage,target,test_V,kP,n,mean_velocity,speed_SD,mean_error,RMS_error,peak_error,within10_pct,saturated_pct,settle_s,max_loop_ms,pos60_mean_error,pos60_RMS,pos60_peak,pos60_within10_pct,pos100_mean_error,pos100_RMS,pos100_peak,pos100_within10_pct,same_gain_step,step125_sample_s,raw_error125,pos60_error125,pos100_error125,step250_sample_s,raw_error250,pos60_error250,pos100_error250,pos60_samples,pos100_samples,kI,integral_end_V,integral_peak_abs_V,comparison\n");
        for (Trial trial : trials) out.append(trial.csv()).append('\n');
        String report = out.toString();
        return positionFeedback ? report.replace("Raw ticks/s", "Position200 ticks/s")
                .replace("raw RMS", "feedback RMS").replace("raw error", "feedback error")
                .replace("mean raw error", "mean feedback error").replace("raw_error", "feedback_error") : report;
    }

    public static final class Trial {
        public final boolean integralComparison;
        public final Stage stage;
        public final double target, testVolts, kP, meanVelocity, speedSd, meanError, rmsError;
        public final double peakError, withinFraction, saturationFraction, settleSeconds, maxLoopSeconds;
        public final int samples, fastSamples, slowSamples;
        public final double kI, integralEndVolts, integralPeakVolts;
        public final double fastMeanError, fastRms, fastPeak, fastWithin;
        public final double slowMeanError, slowRms, slowPeak, slowWithin;
        public final boolean recoveryStep;
        public final double stepSampleSeconds, rawError125, fastError125, slowError125;
        public final double stepSample250Seconds, rawError250, fastError250, slowError250;
        private Trial(Stage stage, double target, double testVolts, double kP, Stats s,
                      double settleSeconds, double maxLoopSeconds, Stats fast, Stats slow,
                      boolean recoveryStep, double stepSampleSeconds, double rawError125, double fastError125,
                      double slowError125, double stepSample250Seconds, double rawError250,
                      double fastError250, double slowError250, double kI, double integralEndVolts, double integralPeakVolts,
                      boolean integralComparison) {
            this.integralComparison = integralComparison;
            this.kI = kI; this.integralEndVolts = integralEndVolts; this.integralPeakVolts = integralPeakVolts;
            this.stage = stage; this.target = target; this.testVolts = testVolts; this.kP = kP;
            fastSamples = fast.count; slowSamples = slow.count;
            this.recoveryStep = recoveryStep;
            this.stepSampleSeconds = stepSampleSeconds; this.rawError125 = rawError125;
            this.fastError125 = fastError125; this.slowError125 = slowError125;
            this.stepSample250Seconds = stepSample250Seconds; this.rawError250 = rawError250;
            this.fastError250 = fastError250; this.slowError250 = slowError250;
            fastMeanError = fast.error / fast.count; fastRms = Math.sqrt(fast.errorSquared / fast.count);
            fastPeak = fast.peak; fastWithin = fast.within / (double) fast.count;
            slowMeanError = slow.error / slow.count; slowRms = Math.sqrt(slow.errorSquared / slow.count);
            slowPeak = slow.peak; slowWithin = slow.within / (double) slow.count;
            samples = s.count;
            meanVelocity = s.velocity / samples;
            speedSd = Math.sqrt(Math.max(0, s.velocitySquared / samples - meanVelocity * meanVelocity));
            meanError = s.error / samples;
            rmsError = Math.sqrt(s.errorSquared / samples);
            peakError = s.peak;
            withinFraction = s.within / (double) samples;
            saturationFraction = s.saturated / (double) samples;
            this.settleSeconds = settleSeconds; this.maxLoopSeconds = maxLoopSeconds;
        }
        public String csv() {
            return String.format(Locale.US, "%s,%.1f,%.2f,%.7f,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%.4f,%.3f",
                    stage, target, testVolts, kP, samples, meanVelocity, speedSd, meanError,
                    rmsError, peakError, withinFraction * 100, saturationFraction * 100,
                    settleSeconds, maxLoopSeconds * 1000)
                    + String.format(Locale.US, ",%.4f,%.4f,%.4f,%.2f,%.4f,%.4f,%.4f,%.2f,%b,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f",
                    fastMeanError, fastRms, fastPeak, fastWithin * 100,
                    slowMeanError, slowRms, slowPeak, slowWithin * 100, recoveryStep,
                    stepSampleSeconds, rawError125, fastError125, slowError125,
                    stepSample250Seconds, rawError250, fastError250, slowError250)
                    + "," + fastSamples + "," + slowSamples
                    + String.format(Locale.US, ",%.7f,%.5f,%.5f,%s", kI, integralEndVolts, integralPeakVolts,
                    integralComparison ? "KI" : "PVS");
        }
    }

    private static final class Stats {
        int count, within, saturated, earlyCount, lateCount;
        double velocity, velocitySquared, error, errorSquared, volts, peak, early, late;
        void add(double v, double e, double applied, boolean clipped, boolean firstHalf) {
            count++; velocity += v; velocitySquared += v * v;
            error += e; errorSquared += e * e; volts += applied;
            peak = Math.max(peak, Math.abs(e));
            if (Math.abs(e) <= 10) within++;
            if (clipped) saturated++;
            if (firstHalf) { early += v; earlyCount++; } else { late += v; lateCount++; }
        }
        double drift() {
            return earlyCount == 0 || lateCount == 0 ? Double.POSITIVE_INFINITY
                    : Math.abs(early / earlyCount - late / lateCount);
        }
    }
}
