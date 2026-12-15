import org.firstinspires.ftc.teamcode.control.ShooterFeedController;
import org.firstinspires.ftc.teamcode.control.ShooterFeedController.Gains;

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
 *   javac -d build/sim TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/*.java tools/shooter-sim/ShooterSim.java
 *   java -cp build/sim ShooterSim
 *
 * Geometry and parts come from the team CAD (Car Copy 1.step):
 *   shooter: goBILDA 5203 1:1 (6000 RPM), 10T:10T chain, 60 mm steel flywheel (551 g*cm^2)
 *   supply:  goBILDA 5203 5.2:1 (1150 RPM), 48 mm GripForce Gecko wheels (assumed 1:1 chain)
 *   ball:    2.8 in diameter, squeezed 0.1 in
 * Numbers marked ASSUMED are not in the CAD; change them if you measure better ones.
 */
public class ShooterSim {

    // ======================= Physical model =======================
    static class Robot {
        // Shooter (5203 1:1): goBILDA spec at 12 V
        double shooterStallTorque = 0.1442;                 // N*m
        double shooterFree = 6000 * 2 * Math.PI / 60;       // rad/s
        double shooterJ = 7.5e-5;   // kg*m^2: flywheel 5.51e-5 + rotor, sprockets, chain (ASSUMED extra)
        double flywheelR = 0.030;
        double shooterTicksPerRev = 28;
        // Supply (5203 5.2:1)
        double supplyStallTorque = 0.775;
        double supplyFree = 1150 * 2 * Math.PI / 60;
        double supplyJ = 1.5e-4;    // Gecko wheels + shaft + reflected rotor (ASSUMED)
        double supplyR = 0.024;     // 48 mm Gecko wheel
        double supplyTicksPerRev = 145.1;
        double stallCurrent = 9.2, freeCurrent = 0.25;
        // Ball
        double ballR = 2.8 * 0.0254 / 2;
        double ballMass = 0.045;    // kg (ASSUMED; swept 25-65 g)
        double compression = 0.1 * 0.0254;
        double stiffness = 6000;    // N/m -> 15 N at 0.1 in (ASSUMED)
        double muFly = 0.6, muSupply = 0.9, muHood = 0.35; // (ASSUMED)
        double overlap = 0.020;     // m travelled while touching supply AND flywheel (ASSUMED)
        double path = 0.066;        // m travelled in contact with flywheel, ~60 deg wrap (ASSUMED)
        double slipV = 0.05;        // m/s, friction smoothing
        // Battery and robot
        double vBatt = 12.6, rBatt = 0.12, otherAmps = 2.0, intakeAmps = 3.0;
        double controlPeriod = 0.012;   // s, robot loop time
        double velWindow = 0.025;       // s, hub velocity measurement window
    }

    static class Result {
        double[] exitV = new double[4];
        int shots;
        double burstTime, spinupTime, overshoot, trackError, minRpm;
        double cost;
    }

    static final double FIRE_TIME = 1.8, END_TIME = 5.0;

    static Result run(Robot r, Gains g, double target, long seed) {
        Random rnd = new Random(seed);
        ShooterFeedController ctrl = new ShooterFeedController(g.copy());
        Result res = new Result();
        res.minRpm = 1e9;

        double ws = 0, wp = 0, posS = 0, posP = 0, t = 0, vb = r.vBatt, vMeas = r.vBatt;
        int logN = (int) (END_TIME * 1000) + 10;
        double[] logS = new double[logN], logP = new double[logN];
        int logged = 0;
        double nextControl = 0, nextLog = 0, lastControl = 0;

        // Balls: 0 queued, 1 in contact, 2 done
        int n = 4;
        int[] state = new int[n];
        double[] s = new double[n], v = new double[n], wb = new double[n];
        double front = -0.003;  // front queued ball's distance to the flywheel contact point
        int nextBall = 0;
        double firstContact = -1, lastExit = -1;
        double ballI = (2.0 / 3.0) * r.ballMass * r.ballR * r.ballR;   // hollow ball (ASSUMED)
        double normal = r.stiffness * r.compression;
        boolean reachedReady = false;

        while (t < END_TIME) {
            boolean contact = false;
            for (int i = 0; i < n; i++) if (state[i] == 1) contact = true;
            double dt = contact ? 2e-5 : 2e-4;

            // ---- encoder log (1 kHz) ----
            if (t >= nextLog && logged < logN) {
                logS[logged] = Math.floor(posS / (2 * Math.PI) * r.shooterTicksPerRev);
                logP[logged] = Math.floor(posP / (2 * Math.PI) * r.supplyTicksPerRev);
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
                vMeas = 0.9 * vMeas + 0.1 * (vb + rnd.nextGaussian() * 0.02);
                double cdt = t - lastControl;
                lastControl = t;
                ctrl.update(cdt > 0 ? cdt : r.controlPeriod, true, target, t >= FIRE_TIME, false,
                        rpmS, rpmP, vMeas);
                nextControl += r.controlPeriod * (0.9 + 0.2 * rnd.nextDouble());
            }

            // ---- motors ----
            double dS = ctrl.shooterPower, dP = ctrl.supplyPower;
            double kS = dS * vb / 12 - ws / r.shooterFree;
            double kP = dP * vb / 12 - wp / r.supplyFree;
            double fricS = r.shooterStallTorque * r.freeCurrent / r.stallCurrent * Math.signum(ws);
            double fricP = r.supplyStallTorque * r.freeCurrent / r.stallCurrent * Math.signum(wp);
            double torqueS = r.shooterStallTorque * kS - fricS;
            double torqueP = r.supplyStallTorque * kP - fricP;
            double amps = r.stallCurrent * (kS * dS + kP * dP) + r.otherAmps
                    + r.intakeAmps * Math.abs(ctrl.intakePower);
            vb = r.vBatt - r.rBatt * amps;

            // ---- balls ----
            double vf = ws * r.flywheelR, vp = wp * r.supplyR;
            for (int i = 0; i < n; i++) {
                if (state[i] != 1) continue;
                double uf = vf - (v[i] + wb[i] * r.ballR);
                double ff = r.muFly * normal * Math.tanh(uf / r.slipV);
                double fp = 0, fh = 0;
                if (s[i] < r.overlap) {
                    double up = vp - (v[i] - wb[i] * r.ballR);
                    fp = r.muSupply * normal * Math.tanh(up / r.slipV);
                } else {
                    double uh = -(v[i] - wb[i] * r.ballR);
                    fh = r.muHood * normal * Math.tanh(uh / r.slipV);
                }
                v[i] += (ff + fp + fh) / r.ballMass * dt;
                wb[i] += r.ballR * (ff - fp - fh) / ballI * dt;
                torqueS -= ff * r.flywheelR;
                torqueP -= fp * r.supplyR;
                s[i] += Math.max(v[i], 0) * dt;
                if (s[i] >= r.path) {
                    state[i] = 2;
                    res.exitV[res.shots++] = v[i];
                    lastExit = t;
                }
            }

            // ---- queue pushed by the supply ----
            if (nextBall < n && t >= FIRE_TIME && vp > 0) {
                double limit = 0;   // can't pass the ball ahead of it
                if (nextBall > 0 && state[nextBall - 1] == 1) limit = s[nextBall - 1] - 2 * r.ballR;
                front = Math.min(front + vp * dt, limit);
                torqueP -= 0.01;    // rolling resistance of the queue
                if (front >= 0 && (nextBall == 0 || state[nextBall - 1] != 1 || s[nextBall - 1] >= 2 * r.ballR)) {
                    state[nextBall] = 1;
                    s[nextBall] = 0;
                    v[nextBall] = vp;
                    wb[nextBall] = 0;
                    if (firstContact < 0) firstContact = t;
                    nextBall++;
                    front -= 2 * r.ballR;
                }
            }

            // ---- integrate ----
            ws += torqueS / r.shooterJ * dt;
            wp += torqueP / r.supplyJ * dt;
            posS += ws * dt;
            posP += wp * dt;
            t += dt;

            double rpm = ws * 60 / (2 * Math.PI);
            if (t < FIRE_TIME) {
                if (!reachedReady && Math.abs(rpm - target) < 0.02 * target) {
                    reachedReady = true;
                    res.spinupTime = t;
                }
                res.overshoot = Math.max(res.overshoot, (rpm - target) / target);
                if (t > FIRE_TIME - 0.5) res.trackError = Math.max(res.trackError, Math.abs(rpm - target) / target);
            } else if (firstContact >= 0 && res.shots < n) {
                res.minRpm = Math.min(res.minRpm, rpm);
            }
            if (res.shots == n && t > lastExit + 0.3) break;
        }
        if (!reachedReady) res.spinupTime = FIRE_TIME;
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
            res.cost = 300 * cv + 150 * Math.max(0, worstDrop)
                    + 3 * res.burstTime
                    + 1.0 * res.spinupTime
                    + 200 * Math.max(0, res.overshoot - 0.03)
                    + 100 * res.trackError;
        }
        return res;
    }

    // ======================= Scenarios =======================
    static final double[] TARGETS = {3000, 4500};
    static final double[] MASSES = {0.025, 0.045, 0.065};

    static double score(Gains g, boolean print, String label) {
        double sum = 0, worst = 0;
        int k = 0;
        if (print) System.out.println("---- " + label);
        for (double target : TARGETS) {
            for (double m : MASSES) {
                Robot r = new Robot();
                r.ballMass = m;
                Result res = run(r, g, target, 1234 + k++);
                sum += res.cost;
                worst = Math.max(worst, res.cost);
                if (print) {
                    StringBuilder sb = new StringBuilder();
                    for (int i = 0; i < res.shots; i++) sb.append(String.format(Locale.US, "%5.2f ", res.exitV[i]));
                    System.out.printf(Locale.US,
                            "  target %4.0f, ball %2.0f g | exit m/s: %s| spread %4.1f%% | burst %.2f s | min %4.0f RPM | spin-up %.2f s | overshoot %4.1f%%%n",
                            target, m * 1000, sb, spread(res) * 100, res.burstTime, res.minRpm,
                            res.spinupTime, Math.max(0, res.overshoot) * 100);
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
    // Parameter vector: log-scaled gains plus linear pacing numbers.
    static final String[] NAMES = {"shooterKP", "shooterKI", "shooterKD", "shooterKF",
            "supplyKP", "supplyKI", "supplyKF", "feedRpm", "gateHi", "gateLo", "boost"};
    static final boolean[] LOG = {true, true, true, true, true, true, true, true, false, false, false};
    static final double[] MIN = {1e-6, 1e-7, 1e-8, 5e-5, 1e-5, 1e-6, 2e-4, 50, -0.05, 0.0, 0.0};
    static final double[] MAX = {0.1, 0.01, 0.01, 5e-4, 0.05, 0.05, 2e-3, 1150, 0.10, 0.25, 0.4};

    static double[] toVec(Gains g) {
        return new double[]{g.shooterKP, g.shooterKI, g.shooterKD, g.shooterKF,
                g.supplyKP, g.supplyKI, g.supplyKF, g.feedRpm, g.gateHi, g.gateLo, g.boost};
    }

    static Gains fromVec(double[] x, Gains base) {
        Gains g = base.copy();
        g.shooterKP = x[0]; g.shooterKI = x[1]; g.shooterKD = x[2]; g.shooterKF = x[3];
        g.supplyKP = x[4]; g.supplyKI = x[5]; g.supplyKF = x[6]; g.feedRpm = x[7];
        g.gateHi = Math.min(x[8], x[9] - 0.005); g.gateLo = x[9]; g.boost = x[10];
        return g;
    }

    static Gains tune(Gains start, int iters, long seed) {
        Random rnd = new Random(seed);
        double[] best = toVec(start);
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
                "  shooter  kP=%.6f kI=%.6f kD=%.7f kF=%.7f%n" +
                "  supply   kP=%.6f kI=%.6f kD=%.6f kF=%.7f  minPower=%.2f%n" +
                "  feedRpm=%.0f  gateHi=%.3f  gateLo=%.3f  boost=%.3f%n",
                g.shooterKP, g.shooterKI, g.shooterKD, g.shooterKF,
                g.supplyKP, g.supplyKI, g.supplyKD, g.supplyKF, g.supplyMinPower,
                g.feedRpm, g.gateHi, g.gateLo, g.boost);
    }

    public static void main(String[] args) {
        int iters = args.length > 0 ? Integer.parseInt(args[0]) : 1500;

        // 1) What the robot does today: your tuned shooter gains, supply at full power, no pacing.
        Gains today = new Gains();
        today.shooterKP = 0.032526; today.shooterKI = 0.000586; today.shooterKD = 0.002647; today.shooterKF = 0.007401;
        today.supplyKP = 0; today.supplyKI = 0; today.supplyKD = 0; today.supplyKF = 1.0; // = full power
        today.supplyMinPower = 0; today.feedRpm = 1; today.collectRpm = 1;
        today.gateHi = 10; today.gateLo = 11; today.boost = 0;
        score(today, true, "TODAY: your gains, supply full power, no pacing");

        // 2) Starting point for the search.
        Gains start = new Gains();
        start.shooterKP = 0.032526; start.shooterKI = 0.000586; start.shooterKD = 0.002647; start.shooterKF = 1.0 / 6000;
        start.supplyKP = 0.002; start.supplyKI = 0.002; start.supplyKD = 0; start.supplyKF = 1.0 / 1150;
        start.supplyMinPower = 0.0; start.feedRpm = 300; start.collectRpm = 1000;
        start.gateHi = 0.02; start.gateLo = 0.06; start.boost = 0.05;
        score(start, true, "START: your P/I/D with F=1/6000, supply PIDF 300 RPM, pacing");

        // 3) Search, once letting the supply brake and once not, keep the better one.
        System.out.println("Tuning (supply may not brake)...");
        Gains a = tune(start, iters, 1);
        Gains startBrake = start.copy();
        startBrake.supplyMinPower = -1.0;
        System.out.println("Tuning (supply may brake)...");
        Gains b = tune(startBrake, iters, 2);
        double sa = score(a, false, ""), sb = score(b, false, "");
        Gains best = sa <= sb ? a : b;
        System.out.printf(Locale.US, "no-brake score %.2f, brake score %.2f%n", sa, sb);

        score(best, true, "TUNED");
        System.out.println("TUNED GAINS:");
        printGains(best);

        // 4) Robustness: heavier flywheel load / weaker battery / different friction.
        Robot[] variants = new Robot[4];
        for (int i = 0; i < 4; i++) variants[i] = new Robot();
        variants[0].vBatt = 12.0;
        variants[1].shooterJ *= 1.3;
        variants[2].muFly = 0.45; variants[2].stiffness = 9000;
        variants[3].overlap = 0.035;
        String[] vn = {"battery 12.0 V", "flywheel inertia +30%", "less grip, stiffer ball", "longer supply overlap"};
        System.out.println("---- ROBUSTNESS (tuned gains, 4500 RPM, 45 g ball)");
        for (int i = 0; i < 4; i++) {
            Result res = run(variants[i], best, 4500, 99);
            StringBuilder sbx = new StringBuilder();
            for (int k = 0; k < res.shots; k++) sbx.append(String.format(Locale.US, "%5.2f ", res.exitV[k]));
            System.out.printf(Locale.US, "  %-24s exit m/s: %s| spread %4.1f%% | burst %.2f s%n",
                    vn[i], sbx, spread(res) * 100, res.burstTime);
        }
    }
}
