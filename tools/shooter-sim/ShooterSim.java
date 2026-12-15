import org.firstinspires.ftc.teamcode.control.ShooterFeedController;
import org.firstinspires.ftc.teamcode.control.ShooterFeedController.Gains;

import java.io.File;
import java.util.Locale;
import java.util.Random;

/**
 * Team 33541 shooter + supply simulator and PIDF tuner.
 *
 * Runs the robot's own ShooterFeedController (same Java file as on the robot) against a
 * physics model of the shooter, supply, ball and battery, then searches for the gains that
 * give the most consistent 4-ball burst.
 *
 * Build and run from the repo root (any JDK 8+):
 *   javac -d build/sim TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/*.java tools/shooter-sim/*.java
 *   java -cp build/sim ShooterSim [iterations] [--robot tools/shooter-sim/robot.properties] [--feed RPM]
 *   --feed fixes the supply feed speed (how fast the balls come out) instead of searching it.
 *
 * The physics is in ShooterPlant. If tools/shooter-sim/robot.properties exists (written by
 * SysIdFit from logs recorded on the robot), its fitted numbers replace the estimates below,
 * so the tuning is done against the real robot. See README.md.
 *
 * Geometry and parts come from the team CAD (Car Copy 1.step):
 *   shooter: goBILDA 5203 1:1 (6000 RPM), 10T:10T chain, 60 mm steel flywheel (551 g*cm^2)
 *   supply:  goBILDA 5203 5.2:1 (1150 RPM), 48 mm GripForce Gecko wheels (assumed 1:1 chain)
 *   ball:    2.8 in diameter, squeezed 0.1 in
 * Numbers marked ASSUMED are not in the CAD; change them if you measure better ones.
 */
public class ShooterSim {

    static class Result {
        double[] exitV = new double[4], exitT = new double[4];
        /** Average gap between balls (s) and how uneven the gaps are (std / mean). */
        double meanGap, gapCv;
        int shots;
        double burstTime, spinupTime, overshoot, trackError, minRpm;
        /** While firing: mean |shooter - target| / target, and mean |supply - feedRpm| / feedRpm. */
        double burstTrack, supplyTrack;
        double burstT, supplyN;
        double cost;
    }

    static final double FIRE_TIME = 1.8, END_TIME = 5.0;

    /** The robot numbers: robot.properties (fitted by SysIdFit) if present, else defaults. */
    static ShooterPlant.Params robot = new ShooterPlant.Params();

    static Result run(ShooterPlant.Params r, Gains g, double target, long seed) {
        Random rnd = new Random(seed);
        ShooterFeedController ctrl = new ShooterFeedController(g.copy());
        ShooterPlant plant = new ShooterPlant(r);
        Result res = new Result();
        res.minRpm = 1e9;

        double vMeas = r.vBatt;
        int logN = (int) (END_TIME * 1000) + 10;
        double[] logS = new double[logN], logP = new double[logN];
        int logged = 0;
        double nextControl = 0, nextLog = 0, lastControl = 0;

        int n = 4;
        double firstContact = -1, lastExit = -1;
        boolean reachedReady = false;

        while (plant.t < END_TIME) {
            double t = plant.t;
            double dt = plant.anyContact() ? 2e-5 : 2e-4;

            // ---- encoder log (1 kHz) ----
            if (t >= nextLog && logged < logN) {
                logS[logged] = plant.shooterTicks();
                logP[logged] = plant.supplyTicks();
                logged++;
                nextLog += 0.001;
            }

            // ---- robot control loop ----
            if (t >= nextControl) {
                int back = (int) Math.round(r.velWindow * 1000);
                int now = logged - 1, past = Math.max(0, now - back);
                double win = Math.max(0.001, (now - past) * 0.001);
                double rpmS = (logS[now] - logS[past]) / win * 60 / r.shooterTicksPerRev;
                double rpmP = (logP[now] - logP[past]) / win * 60 / r.supplyTicksPerRev;
                vMeas = 0.9 * vMeas + 0.1 * (plant.vb + rnd.nextGaussian() * 0.02);
                double cdt = t - lastControl;
                lastControl = t;
                ctrl.update(cdt > 0 ? cdt : r.controlPeriod, true, target, t >= FIRE_TIME, false,
                        rpmS, rpmP, vMeas);
                if (t >= FIRE_TIME + 0.25 && res.shots < n) {
                    // Supply must actually run at the feed speed (a steady, fast stream).
                    res.supplyTrack += Math.abs(rpmP - g.feedRpm) / g.feedRpm;
                    res.supplyN++;
                }
                nextControl += r.controlPeriod * (0.9 + 0.2 * rnd.nextDouble());
            }

            int shotsBefore = plant.shots;
            plant.forces(dt, ctrl.shooterPower, ctrl.supplyPower, ctrl.intakePower, Double.NaN);
            for (int i = shotsBefore; i < plant.shots && res.shots < n; i++) {
                res.exitT[res.shots] = t;
                res.exitV[res.shots++] = plant.exitV[i];
                lastExit = t;
            }

            // ---- queue pushed by the supply ----
            if (t >= FIRE_TIME) {
                plant.feedQueue(dt, n);
                if (firstContact < 0 && plant.injected > 0) firstContact = t;
            }

            plant.integrate(dt);

            double rpm = plant.shooterRpm();
            t = plant.t;
            if (t < FIRE_TIME) {
                if (!reachedReady && Math.abs(rpm - target) < 0.02 * target) {
                    reachedReady = true;
                    res.spinupTime = t;
                }
                res.overshoot = Math.max(res.overshoot, (rpm - target) / target);
                if (t > FIRE_TIME - 0.5) res.trackError = Math.max(res.trackError, Math.abs(rpm - target) / target);
            } else if (firstContact >= 0 && res.shots < n) {
                res.minRpm = Math.min(res.minRpm, rpm);
                // Shooter must hold the target while firing, not just give equal (slow) shots.
                res.burstTrack += Math.abs(rpm - target) / target * dt;
                res.burstT += dt;
            }
            if (res.shots == n && t > lastExit + 0.3) break;
        }
        if (!reachedReady) res.spinupTime = FIRE_TIME;
        if (res.burstT > 0) res.burstTrack /= res.burstT;
        if (res.supplyN > 0) res.supplyTrack /= res.supplyN;
        res.burstTime = res.shots > 0 ? lastExit - FIRE_TIME : END_TIME;

        // ---- cost ----
        if (res.shots < n) {
            res.cost = 1000 + 100 * (n - res.shots);
        } else {
            double mean = 0;
            for (double x : res.exitV) mean += x / n;
            double var = 0;
            for (double x : res.exitV) var += (x - mean) * (x - mean) / n;
            double cv = Math.sqrt(var) / mean;
            double worstDrop = 0;
            for (int i = 1; i < n; i++) worstDrop = Math.max(worstDrop, (res.exitV[0] - res.exitV[i]) / res.exitV[0]);
            // Even spacing between balls (a steady stream, no pauses).
            double gapMean = (res.exitT[n - 1] - res.exitT[0]) / (n - 1), gapVar = 0;
            for (int i = 1; i < n; i++) {
                double gap = res.exitT[i] - res.exitT[i - 1];
                gapVar += (gap - gapMean) * (gap - gapMean) / (n - 1);
            }
            res.meanGap = gapMean;
            res.gapCv = gapMean > 0 ? Math.sqrt(gapVar) / gapMean : 0;
            res.cost = 300 * cv + 150 * Math.max(0, worstDrop)
                    + 20 * res.gapCv
                    + 150 * res.burstTrack
                    + 200 * res.supplyTrack
                    + 3 * res.burstTime
                    + 1.0 * res.spinupTime
                    + 200 * Math.max(0, res.overshoot - 0.03)
                    + 500 * res.trackError;
        }
        return res;
    }

    // ======================= Scenarios =======================
    static final double[] TARGETS = {3000, 4500};
    /** Ball weights to test: 25-65 g if unknown, +/-15% around the weighed ball otherwise. */
    static double[] MASSES = {0.025, 0.045, 0.065};

    /**
     * Runs per scenario. The robot loop timing and the shooter's on/off switching make every
     * run a little different, so each scenario is averaged over several, otherwise the search
     * rewards gains that were only lucky.
     */
    static final int SEEDS = 3;

    static double score(Gains g, boolean print, String label) {
        double sum = 0, worst = 0;
        int k = 0, scenario = 0;
        if (print) System.out.println("---- " + label);
        for (double target : TARGETS) {
            for (double m : MASSES) {
                double scenarioCost = 0, spreadSum = 0, burstSum = 0, minRpm = 1e9, gapSum = 0, gapCvSum = 0;
                Result worstRun = null;
                for (int s = 0; s < SEEDS; s++) {
                    ShooterPlant.Params r = robot.copy();
                    r.ballMass = m;
                    Result res = run(r, g, target, 1234 + 97 * scenario + s);
                    scenarioCost += res.cost / SEEDS;
                    spreadSum += spread(res);
                    burstSum += res.burstTime;
                    gapSum += res.meanGap;
                    gapCvSum += res.gapCv;
                    minRpm = Math.min(minRpm, res.minRpm);
                    if (worstRun == null || spread(res) > spread(worstRun)) worstRun = res;
                    k++;
                }
                scenario++;
                sum += scenarioCost * SEEDS;
                worst = Math.max(worst, scenarioCost);
                if (print) {
                    StringBuilder sb = new StringBuilder();
                    for (int i = 0; i < worstRun.shots; i++) sb.append(String.format(Locale.US, "%5.2f ", worstRun.exitV[i]));
                    System.out.printf(Locale.US,
                            "  target %4.0f, ball %2.0f g | spread avg %4.1f%% worst %5.1f%% (exit m/s %s) | gap %3.0f ms +/-%2.0f%% | min %4.0f RPM | spin-up %.2f s | overshoot %4.1f%%%n",
                            target, m * 1000, spreadSum / SEEDS * 100, spread(worstRun) * 100, sb.toString().trim(),
                            gapSum / SEEDS * 1000, gapCvSum / SEEDS * 100, minRpm, worstRun.spinupTime,
                            Math.max(0, worstRun.overshoot) * 100);
                }
            }
        }
        double total = sum / k + 0.5 * worst;
        if (print) System.out.printf(Locale.US, "  score %.2f (lower is better)%n", total);
        return total;
    }

    static double spread(Result r) {
        if (r.shots < 4) return 1;
        double lo = 1e9, hi = -1e9;
        for (double x : r.exitV) { lo = Math.min(lo, x); hi = Math.max(hi, x); }
        return (hi - lo) / hi;
    }

    // ======================= Tuner =======================
    // Parameter vector: log-scaled gains plus the (linear) feeding boost.
    static final String[] NAMES = {"shooterKP", "shooterKI", "shooterKD", "shooterKF",
            "supplyKP", "supplyKI", "supplyKF", "feedRpm", "boost"};
    static final boolean[] LOG = {true, true, true, true, true, true, true, true, false};
    static final double[] MIN = {1e-6, 1e-7, 1e-8, 5e-5, 1e-5, 1e-6, 2e-4, 100, 0.0};
    static final double[] MAX = {0.1, 0.01, 0.01, 5e-4, 0.05, 0.05, 2e-3, 1150, 0.5};

    static double[] toVec(Gains g) {
        return new double[]{g.shooterKP, g.shooterKI, g.shooterKD, g.shooterKF,
                g.supplyKP, g.supplyKI, g.supplyKF, g.feedRpm, g.boost};
    }

    static Gains fromVec(double[] x, Gains base) {
        Gains g = base.copy();
        g.shooterKP = x[0]; g.shooterKI = x[1]; g.shooterKD = x[2]; g.shooterKF = x[3];
        g.supplyKP = x[4]; g.supplyKI = x[5]; g.supplyKF = x[6]; g.feedRpm = x[7];
        g.boost = x[8];
        return g;
    }

    static Gains tune(Gains start, int iters, long seed) {
        Random rnd = new Random(seed);
        double[] best = toVec(start);
        for (int i = 0; i < best.length; i++) best[i] = Math.max(MIN[i], Math.min(MAX[i], best[i]));
        double bestScore = score(fromVec(best, start), false, "");
        double step = 0.5;
        for (int it = 0; it < iters; it++) {
            double[] x = best.clone();
            int changes = 1 + rnd.nextInt(3);
            for (int c = 0; c < changes; c++) {
                int i = rnd.nextInt(x.length);
                if (LOG[i]) x[i] *= Math.exp(rnd.nextGaussian() * step);
                else x[i] += rnd.nextGaussian() * step * 0.05;
                x[i] = Math.max(MIN[i], Math.min(MAX[i], x[i]));
            }
            double sc = score(fromVec(x, start), false, "");
            if (sc < bestScore) {
                bestScore = sc;
                best = x;
            }
            if (it % 100 == 99) {
                step = Math.max(0.08, step * 0.85);
                System.out.printf(Locale.US, "  iter %4d  best score %.2f%n", it + 1, bestScore);
            }
        }
        return fromVec(best, start);
    }

    static void printGains(Gains g) {
        System.out.printf(Locale.US,
                "  shooter  kP=%.6g kI=%.6g kD=%.6g kF=%.6g%n" +
                "  supply   kP=%.6g kI=%.6g kD=%.6g kF=%.6g  minPower=%.2f%n" +
                "  feedRpm=%.0f  boost=%.4f%n",
                g.shooterKP, g.shooterKI, g.shooterKD, g.shooterKF,
                g.supplyKP, g.supplyKI, g.supplyKD, g.supplyKF, g.supplyMinPower,
                g.feedRpm, g.boost);
    }

    public static void main(String[] args) {
        int iters = 1500;
        File robotFile = new File("tools/shooter-sim/robot.properties");
        for (int i = 0; i < args.length; i++) {
            if (args[i].equals("--robot")) robotFile = new File(args[++i]);
            else if (args[i].equals("--feed")) { MIN[7] = MAX[7] = Double.parseDouble(args[++i]); }
            else iters = Integer.parseInt(args[i]);
        }
        if (robotFile.isFile()) {
            try {
                robot = ShooterPlant.Params.load(robotFile);
            } catch (java.io.IOException e) {
                throw new RuntimeException(e);
            }
            System.out.println("Using fitted robot numbers from " + robotFile + " (" + robot.loaded.size() + " values)");
            if (robot.loaded.contains("ballMass")) {
                double m = robot.ballMass;
                MASSES = new double[]{0.85 * m, m, 1.15 * m};
            }
        } else {
            System.out.println("No " + robotFile + ": using estimated robot numbers (run SysIdFit to measure them)");
        }

        // 1) Your original hand-tuned shooter gains, supply at full power.
        Gains today = new Gains();
        today.shooterKP = 0.032526; today.shooterKI = 0.000586; today.shooterKD = 0.002647; today.shooterKF = 0.007401;
        today.supplyKP = 0; today.supplyKI = 0; today.supplyKD = 0; today.supplyKF = 1.0; // = full power
        today.supplyMinPower = 0; today.feedRpm = 1; today.collectRpm = 1;
        today.boost = 0;
        score(today, true, "ORIGINAL: your hand-tuned shooter gains, supply full power");

        // 2) Starting point for the search.
        Gains start = new Gains();
        start.shooterKP = 0.032526; start.shooterKI = 0.000586; start.shooterKD = 0.002647; start.shooterKF = 1.0 / 6000;
        start.supplyKP = 0.002; start.supplyKI = 0.002; start.supplyKD = 0; start.supplyKF = 1.0 / 1150;
        start.supplyMinPower = 0.0; start.feedRpm = 600; start.collectRpm = 1000;
        start.boost = 0.05;
        double startScore = score(start, true, "START: your P/I/D with F=1/6000, supply PIDF 600 RPM");

        // The gains on the robot right now; search from whichever start is better.
        Gains current = Gains.tuned();
        double currentScore = score(current, true, "CURRENT: gains in ShooterFeedController.Gains.tuned()");
        if (currentScore < startScore) start = current;

        // 3) Search, once letting the supply brake and once not, keep the better one.
        System.out.println("Tuning (supply may not brake)...");
        Gains a = tune(start, iters, 1);
        Gains startBrake = start.copy();
        startBrake.supplyMinPower = start.supplyMinPower < 0 ? 0.0 : -1.0;
        System.out.println("Tuning (supply may brake)...");
        Gains b = tune(startBrake, iters, 2);
        double sa = score(a, false, ""), sb = score(b, false, "");
        Gains best = sa <= sb ? a : b;
        System.out.printf(Locale.US, "first search %.2f, second search (supply braking %s) %.2f%n",
                sa, startBrake.supplyMinPower < 0 ? "allowed" : "off", sb);

        score(best, true, "TUNED");
        System.out.println("TUNED GAINS:");
        printGains(best);

        // 4) Robustness: heavier flywheel load / weaker battery / different friction.
        ShooterPlant.Params[] variants = new ShooterPlant.Params[4];
        for (int i = 0; i < 4; i++) variants[i] = robot.copy();
        variants[0].vBatt = 12.0;
        variants[1].shooterJ *= 1.3;
        variants[2].muFly = 0.45; variants[2].stiffness = 9000;
        variants[3].overlap = 0.035;
        String[] vn = {"battery 12.0 V", "flywheel inertia +30%", "less grip, stiffer ball", "longer supply overlap"};
        System.out.printf(Locale.US, "---- ROBUSTNESS (tuned gains, 4500 RPM, %.0f g ball)%n", robot.ballMass * 1000);
        for (int i = 0; i < 4; i++) {
            Result res = run(variants[i], best, 4500, 99);
            StringBuilder sbx = new StringBuilder();
            for (int k = 0; k < res.shots; k++) sbx.append(String.format(Locale.US, "%5.2f ", res.exitV[k]));
            System.out.printf(Locale.US, "  %-24s exit m/s: %s| spread %4.1f%% | burst %.2f s%n",
                    vn[i], sbx, spread(res) * 100, res.burstTime);
        }
    }
}
