import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Date;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

/**
 * Team 33541: fits the simulator (ShooterPlant) to logs recorded on the robot by the
 * "33541: Shooter SysId" OpMode, and saves the result as robot.properties for ShooterSim.
 *
 * Each log is replayed through the physics model with the exact motor powers and battery
 * voltage the robot used, and the unknown numbers are adjusted until the simulated encoder
 * speeds (and motor currents) match the measured ones:
 *   shooter_step logs -> flywheel inertia, friction, motor free speed and strength
 *   supply_step logs  -> the same for the supply
 *   burst logs        -> ball grip, hood rubbing and how the supply pushes the queue
 *                        (needs the ball weight)
 *   all logs          -> robot loop time, hub velocity window, battery resistance
 *
 * Run from the repo root after building (see README.md):
 *   java -cp build/sim SysIdFit [--ball-mass 45] [--exit-speed 3000:3.9,4500:5.4] [--out file] logs...
 *     --ball-mass   weight of one ball in grams (needed to fit the burst logs)
 *     --exit-speed  measured average ball exit speed in m/s for each burst target RPM, e.g. from
 *                   slow-motion video (optional, but without it the exit speed is a guess:
 *                   the shooter's speed can't tell ball speed apart from spin and rubbing)
 *     --out         where to write the fitted numbers (default tools/shooter-sim/robot.properties)
 *     logs          CSV files or folders of them
 */
public class SysIdFit {

    static final double VEL_WINDOW = 0.03;  // s, speed from encoder positions (same for log and sim)

    // ======================= Logs =======================
    static class Log {
        String name, test;
        Map<String, String> meta = new HashMap<String, String>();
        int n;
        double[] t, dS, dP, dI, feed, posS, velS, posP, velP, volt, ampS, ampP;
        double tprS = 28, tprP = 145.1;
        int balls;
        double[] rpmS, rpmP;  // measured speeds from positions
    }

    static Log read(File f) throws IOException {
        Log L = new Log();
        L.name = f.getName();
        List<String[]> rows = new ArrayList<String[]>();
        String[] header = null;
        BufferedReader r = new BufferedReader(new InputStreamReader(new FileInputStream(f), "UTF-8"));
        try {
            String line;
            while ((line = r.readLine()) != null) {
                line = line.trim();
                if (line.isEmpty()) continue;
                if (line.startsWith("#")) {
                    for (String kv : line.substring(1).trim().split("\\s+")) {
                        int eq = kv.indexOf('=');
                        if (eq > 0) L.meta.put(kv.substring(0, eq), kv.substring(eq + 1));
                    }
                } else if (header == null) {
                    header = line.split(",", -1);
                } else {
                    rows.add(line.split(",", -1));
                }
            }
        } finally {
            r.close();
        }
        if (header == null) throw new IOException("no header in " + f);
        L.test = L.meta.containsKey("test") ? L.meta.get("test") : "";
        if (L.meta.containsKey("shooterTicksPerRev")) L.tprS = Double.parseDouble(L.meta.get("shooterTicksPerRev"));
        if (L.meta.containsKey("supplyTicksPerRev")) L.tprP = Double.parseDouble(L.meta.get("supplyTicksPerRev"));
        L.balls = L.meta.containsKey("balls") ? Integer.parseInt(L.meta.get("balls")) : 0;
        L.n = rows.size();
        L.t = col(header, rows, "t");
        L.dS = col(header, rows, "shooterPower");
        L.dP = col(header, rows, "supplyPower");
        L.dI = col(header, rows, "intakePower");
        L.feed = col(header, rows, "feed");
        L.posS = col(header, rows, "shooterPos");
        L.velS = col(header, rows, "shooterVel");
        L.posP = col(header, rows, "supplyPos");
        L.velP = col(header, rows, "supplyVel");
        L.volt = col(header, rows, "voltage");
        L.ampS = col(header, rows, "shooterAmps");
        L.ampP = col(header, rows, "supplyAmps");
        L.rpmS = rpmFromPos(L.t, L.posS, L.tprS);
        L.rpmP = rpmFromPos(L.t, L.posP, L.tprP);
        return L;
    }

    static double[] col(String[] header, List<String[]> rows, String name) {
        int c = Arrays.asList(header).indexOf(name);
        double[] out = new double[rows.size()];
        for (int i = 0; i < out.length; i++) {
            String[] row = rows.get(i);
            String v = c >= 0 && c < row.length ? row[c].trim() : "";
            out[i] = v.isEmpty() ? Double.NaN : Double.parseDouble(v);
        }
        return out;
    }

    /** Speed in RPM from encoder positions over a trailing window (used for log AND sim). */
    static double[] rpmFromPos(double[] t, double[] pos, double ticksPerRev) {
        double[] out = new double[t.length];
        int j = 0;
        for (int k = 0; k < t.length; k++) {
            while (j + 1 < k && t[k] - t[j + 1] >= VEL_WINDOW) j++;
            out[k] = k == j ? 0 : (pos[k] - pos[j]) / (t[k] - t[j]) * 60 / ticksPerRev;
        }
        return out;
    }

    // ======================= Replay =======================
    static class Replay {
        double[] rpmS, rpmP, ampS, ampP;
        double[] exitV;
        int shots, injected;
    }

    /**
     * Runs the log's motor powers and voltages through the plant. While the log says "feed",
     * the supply pushes the log's balls into the flywheel, starting front0 metres away
     * (NaN = no balls).
     */
    static Replay replay(Log L, ShooterPlant.Params p, double front0) {
        ShooterPlant plant = new ShooterPlant(p);
        int balls = Double.isNaN(front0) ? 0 : L.balls;
        if (!Double.isNaN(front0)) plant.front = front0;
        plant.t = L.t[0];
        plant.ws = nz(L.velS[0]) / L.tprS * 2 * Math.PI;
        plant.wp = nz(L.velP[0]) / L.tprP * 2 * Math.PI;
        double[] ticksS = new double[L.n], ticksP = new double[L.n];
        Replay out = new Replay();
        out.ampS = new double[L.n];
        out.ampP = new double[L.n];
        for (int k = 0; k < L.n; k++) {
            ticksS[k] = L.posS[0] + plant.shooterTicks();
            ticksP[k] = L.posP[0] + plant.supplyTicks();
            if (k == L.n - 1) break;
            double tEnd = L.t[k + 1];
            boolean first = true;
            while (plant.t < tEnd - 1e-12) {
                double h = Math.min(plant.anyContact() ? 2e-5 : 2e-4, tEnd - plant.t);
                plant.forces(h, nz(L.dS[k]), nz(L.dP[k]), nz(L.dI[k]), L.volt[k]);
                if (nz(L.feed[k]) > 0.5) plant.feedQueue(h, balls);
                if (first) {
                    out.ampS[k] = Math.abs(plant.shooterCurrent);
                    out.ampP[k] = Math.abs(plant.supplyCurrent);
                    first = false;
                }
                plant.integrate(h);
                if (Math.abs(plant.ws) > 2000 || Double.isNaN(plant.ws)) {  // blew up: bad parameters
                    out.rpmS = null;
                    return out;
                }
            }
        }
        out.rpmS = rpmFromPos(L.t, ticksS, L.tprS);
        out.rpmP = rpmFromPos(L.t, ticksP, L.tprP);
        out.exitV = Arrays.copyOf(plant.exitV, plant.shots);
        out.shots = plant.shots;
        out.injected = plant.injected;
        return out;
    }

    static double nz(double v) {
        return Double.isNaN(v) ? 0 : v;
    }

    // ======================= Errors =======================
    /** Mean squared error over samples [from, to), skipping NaNs; mask picks which samples count. */
    static double mse(double[] a, double[] b, int from, int to, boolean[] mask) {
        double s = 0;
        int c = 0;
        for (int k = Math.max(from, 0); k < Math.min(to, a.length); k++) {
            if (mask != null && !mask[k]) continue;
            if (Double.isNaN(a[k]) || Double.isNaN(b[k])) continue;
            double e = a[k] - b[k];
            s += e * e;
            c++;
        }
        return c == 0 ? 0 : s / c;
    }

    static boolean[] fullPowerMask(double[] d) {
        boolean[] m = new boolean[d.length];
        for (int k = 0; k < d.length; k++) m[k] = Math.abs(nz(d[k])) >= 0.95;
        return m;
    }

    // ======================= Motor fits =======================
    /** Which motor a step fit is for: field-name prefix and the matching log columns. */
    static final String[] MOTOR_KEYS = {"J", "Coulomb", "Viscous", "FreeRpm", "StallTorque", "StallCurrent"};

    static ShooterPlant.Params applyMotor(ShooterPlant.Params base, ShooterPlant.Params spec, String m, double[] x) {
        ShooterPlant.Params p = base.copy();
        p.set(m + "J", Math.exp(x[0]));
        p.set(m + "Coulomb", Math.exp(x[1]));
        p.set(m + "Viscous", Math.max(0, Math.exp(x[2]) - 1e-7));
        p.set(m + "FreeRpm", spec.get(m + "FreeRpm") * Math.exp(x[3]));
        // Extra resistance (wires, connectors, controller) lowers stall torque and current together.
        p.set(m + "StallTorque", spec.get(m + "StallTorque") / Math.exp(x[4]));
        p.set(m + "StallCurrent", spec.get(m + "StallCurrent") / Math.exp(x[4]));
        return p;
    }

    static double[] motorStart(ShooterPlant.Params p, ShooterPlant.Params spec, String m) {
        return new double[]{Math.log(p.get(m + "J")), Math.log(p.get(m + "Coulomb")),
                Math.log(p.get(m + "Viscous") + 1e-7),
                Math.log(p.get(m + "FreeRpm") / spec.get(m + "FreeRpm")),
                Math.log(spec.get(m + "StallTorque") / p.get(m + "StallTorque"))};
    }

    static double motorCost(List<Log> logs, ShooterPlant.Params p, boolean shooter) {
        double cost = 0;
        for (Log L : logs) {
            Replay r = replay(L, p, Double.NaN);
            if (r.rpmS == null) return 1e9;
            double rpmErr = shooter ? mse(r.rpmS, L.rpmS, 0, L.n, null) : mse(r.rpmP, L.rpmP, 0, L.n, null);
            double ampErr = shooter
                    ? mse(r.ampS, L.ampS, 0, L.n, fullPowerMask(L.dS))
                    : mse(r.ampP, L.ampP, 0, L.n, fullPowerMask(L.dP));
            double rpmScale = shooter ? 40 : 8;
            cost += rpmErr / (rpmScale * rpmScale) + ampErr / (0.3 * 0.3);
        }
        return cost / logs.size();
    }

    // ======================= Burst fit =======================
    /** First and last sample of the feeding part of a burst log (last + 0.6 s), or null. */
    static int[] feedRange(Log L) {
        int start = -1, end = L.n;
        double lastFeed = -1;
        for (int k = 0; k < L.n; k++) {
            if (nz(L.feed[k]) > 0.5) {
                if (start < 0) start = k;
                lastFeed = L.t[k];
            }
        }
        if (start < 0) return null;
        for (int k = start; k < L.n; k++) if (L.t[k] > lastFeed + 0.6) { end = k; break; }
        return new int[]{start, end};
    }

    /**
     * Starting guess for how far the first ball was from the flywheel: how far the supply wheel
     * surface moved between "feed" and the first sharp drop in shooter speed.
     */
    static double guessFront(Log L, ShooterPlant.Params p) {
        int[] r = feedRange(L);
        if (r == null) return -0.01;
        double dmin = 0;
        double[] dr = new double[L.n];
        for (int k = Math.max(r[0], 1); k < r[1]; k++) {
            dr[k] = (L.rpmS[k] - L.rpmS[k - 1]) / Math.max(1e-4, L.t[k] - L.t[k - 1]);
            dmin = Math.min(dmin, dr[k]);
        }
        for (int k = Math.max(r[0], 1); k < r[1]; k++) {
            if (dr[k] < 0.3 * dmin) {
                double travel = (L.posP[k] - L.posP[r[0]]) / L.tprP * 2 * Math.PI * p.supplyR;
                return clamp(-travel, -0.3, 0);
            }
        }
        return -0.01;
    }

    /**
     * Ball numbers being fitted: flywheel grip, hood rubbing, queue slip. The squeeze force
     * (stiffness x compression) only ever appears multiplied by a grip, so it stays fixed and
     * the grips absorb it.
     */
    static ShooterPlant.Params applyBall(ShooterPlant.Params base, double[] x) {
        ShooterPlant.Params p = base.copy();
        p.muFly = Math.exp(clamp(x[0], Math.log(0.02), Math.log(3.0)));
        p.muHood = Math.exp(clamp(x[1], Math.log(0.005), Math.log(2.0)));
        p.queueSlip = Math.exp(clamp(x[2], Math.log(0.02), 0));
        return p;
    }

    /** How well one burst log matches, with the first ball starting front0 from the flywheel. */
    static double burstLogCost(Log L, ShooterPlant.Params p, double front0, Map<Double, Double> exitSpeeds,
                               Replay[] keep, int keepIndex) {
        Replay r = replay(L, p, front0);
        if (r.rpmS == null) return 1e9;
        if (keep != null) keep[keepIndex] = r;
        int[] range = feedRange(L);
        if (range == null) return 0;
        int from = indexAt(L, L.t[range[0]] - 0.2), to = range[1];
        double cost = mse(r.rpmS, L.rpmS, from, to, null) / (30.0 * 30.0)
                + 0.3 * mse(r.rpmP, L.rpmP, from, to, null) / (10.0 * 10.0)
                + 5.0 * (L.balls - r.shots);   // a ball that never left
        double measured = exitFor(L, exitSpeeds);
        if (measured > 0 && r.shots > 0) {
            double mean = 0;
            for (double v : r.exitV) mean += v / r.shots;
            double e = (mean - measured) / 0.05;
            cost += e * e;
        }
        return cost;
    }

    /** Measured exit speed for this log's target RPM, or 0 if none was given. */
    static double exitFor(Log L, Map<Double, Double> exitSpeeds) {
        if (exitSpeeds.containsKey(-1.0)) return exitSpeeds.get(-1.0);
        double target = L.meta.containsKey("target") ? Double.parseDouble(L.meta.get("target")) : -2;
        Double v = exitSpeeds.get(target);
        return v == null ? 0 : v;
    }

    static double burstCost(List<Log> logs, ShooterPlant.Params p, double[] fronts, Map<Double, Double> exitSpeeds,
                            Replay[] keep) {
        double cost = 0;
        for (int i = 0; i < logs.size(); i++) cost += burstLogCost(logs.get(i), p, fronts[i], exitSpeeds, keep, i);
        return cost / logs.size();
    }

    /** Best starting distance of the first ball for one log: coarse sweep, then a fine one. */
    static double bestFront(Log L, ShooterPlant.Params p, Map<Double, Double> exitSpeeds, double guess) {
        double best = guess, bestCost = burstLogCost(L, p, guess, exitSpeeds, null, 0);
        for (double f = -0.30; f <= 0; f += 0.004) {
            double c = burstLogCost(L, p, f, exitSpeeds, null, 0);
            if (c < bestCost) { bestCost = c; best = f; }
        }
        double center = best;
        for (double f = center - 0.004; f <= center + 0.004; f += 0.0005) {
            double fc = clamp(f, -0.3, 0);
            double c = burstLogCost(L, p, fc, exitSpeeds, null, 0);
            if (c < bestCost) { bestCost = c; best = fc; }
        }
        return best;
    }

    static int indexAt(Log L, double time) {
        for (int k = 0; k < L.n; k++) if (L.t[k] >= time) return k;
        return L.n;
    }

    // ======================= Timing and battery =======================
    static double fitControlPeriod(List<Log> logs) {
        List<Double> d = new ArrayList<Double>();
        for (Log L : logs) for (int k = 1; k < L.n; k++) d.add(L.t[k] - L.t[k - 1]);
        if (d.isEmpty()) return Double.NaN;
        java.util.Collections.sort(d);
        return d.get(d.size() / 2);
    }

    /** Window over which the hub's own velocity is measured, by matching it to positions. */
    static double fitVelWindow(List<Log> logs) {
        double best = Double.NaN, bestErr = Double.MAX_VALUE;
        for (int w = 5; w <= 100; w += 5) {
            double win = w / 1000.0, err = 0;
            int c = 0;
            for (Log L : logs) {
                for (int k = 0; k < L.n; k++) {
                    if (Double.isNaN(L.velS[k]) || L.t[k] - L.t[0] < win) continue;
                    double past = interp(L.t, L.posS, L.t[k] - win);
                    double v = (L.posS[k] - past) / win;
                    err += (v - L.velS[k]) * (v - L.velS[k]);
                    c++;
                }
            }
            if (c > 0 && err / c < bestErr) { bestErr = err / c; best = win; }
        }
        return best;
    }

    static double interp(double[] t, double[] y, double x) {
        int i = Arrays.binarySearch(t, x);
        if (i >= 0) return y[i];
        i = -i - 1;
        if (i <= 0) return y[0];
        if (i >= t.length) return y[t.length - 1];
        double f = (x - t[i - 1]) / (t[i] - t[i - 1]);
        return y[i - 1] + f * (y[i] - y[i - 1]);
    }

    /** Battery resistance from how the voltage sags with motor current (step logs only). */
    static double fitBatteryR(List<Log> logs) {
        double sx = 0, sy = 0, sxx = 0, sxy = 0, lo = 1e9, hi = -1e9;
        int c = 0;
        for (Log L : logs) {
            for (int k = 0; k < L.n; k++) {
                double a = nz(L.ampS[k]) + nz(L.ampP[k]);
                if (Double.isNaN(L.ampS[k]) && Double.isNaN(L.ampP[k])) continue;
                sx += a; sy += L.volt[k]; sxx += a * a; sxy += a * L.volt[k]; c++;
                lo = Math.min(lo, a); hi = Math.max(hi, a);
            }
        }
        if (c < 20 || hi - lo < 2) return Double.NaN;
        double slope = (c * sxy - sx * sy) / (c * sxx - sx * sx);
        return clamp(-slope, 0.01, 0.5);
    }

    // ======================= Nelder-Mead =======================
    interface Fn { double f(double[] x); }

    static double[] minimize(Fn fn, double[] x0, double step, int maxEvals) {
        int n = x0.length;
        double[][] s = new double[n + 1][];
        double[] fs = new double[n + 1];
        s[0] = x0.clone();
        fs[0] = fn.f(s[0]);
        for (int i = 0; i < n; i++) {
            s[i + 1] = x0.clone();
            s[i + 1][i] += step;
            fs[i + 1] = fn.f(s[i + 1]);
        }
        int evals = n + 1;
        while (evals < maxEvals) {
            Integer[] idx = new Integer[n + 1];
            for (int i = 0; i <= n; i++) idx[i] = i;
            final double[] ff = fs;
            Arrays.sort(idx, (a, b) -> Double.compare(ff[a], ff[b]));
            double[][] s2 = new double[n + 1][];
            double[] f2 = new double[n + 1];
            for (int i = 0; i <= n; i++) { s2[i] = s[idx[i]]; f2[i] = fs[idx[i]]; }
            s = s2;
            fs = f2;
            if (Math.abs(fs[n] - fs[0]) < 1e-7 * (1 + Math.abs(fs[0]))) break;
            double[] c = new double[n];
            for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) c[j] += s[i][j] / n;
            double[] xr = lin(c, s[n], -1.0);
            double fr = fn.f(xr); evals++;
            if (fr < fs[0]) {
                double[] xe = lin(c, s[n], -2.0);
                double fe = fn.f(xe); evals++;
                if (fe < fr) { s[n] = xe; fs[n] = fe; } else { s[n] = xr; fs[n] = fr; }
            } else if (fr < fs[n - 1]) {
                s[n] = xr; fs[n] = fr;
            } else {
                double[] xc = fr < fs[n] ? lin(c, s[n], -0.5) : lin(c, s[n], 0.5);
                double fc = fn.f(xc); evals++;
                if (fc < Math.min(fr, fs[n])) {
                    s[n] = xc; fs[n] = fc;
                } else {
                    for (int i = 1; i <= n; i++) {
                        s[i] = lin(s[0], s[i], 0.5);
                        fs[i] = fn.f(s[i]); evals++;
                    }
                }
            }
        }
        int best = 0;
        for (int i = 1; i <= n; i++) if (fs[i] < fs[best]) best = i;
        return s[best];
    }

    /** c + a * (p - c) */
    static double[] lin(double[] c, double[] p, double a) {
        double[] out = new double[c.length];
        for (int i = 0; i < c.length; i++) out[i] = c[i] + a * (p[i] - c[i]);
        return out;
    }

    static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    /** Fit from a few starting points and keep the best (the cost can have local minima). */
    static double[] multiStart(Fn fn, double[] x0, double[] spread, int starts, int evals) {
        double[] best = null;
        double bestF = Double.MAX_VALUE;
        java.util.Random rnd = new java.util.Random(7);
        for (int s = 0; s < starts; s++) {
            double[] x = x0.clone();
            if (s > 0) for (int i = 0; i < x.length; i++) x[i] += rnd.nextGaussian() * spread[i];
            double[] r = minimize(fn, x, 0.3, evals);
            r = minimize(fn, r, 0.05, evals / 2);  // restart to refine
            double f = fn.f(r);
            if (f < bestF) { bestF = f; best = r; }
        }
        return best;
    }

    // ======================= Main =======================
    public static void main(String[] args) throws IOException {
        double ballMass = Double.NaN;
        Map<Double, Double> exitSpeeds = new HashMap<Double, Double>();
        File outFile = new File("tools/shooter-sim/robot.properties");
        List<File> files = new ArrayList<File>();
        for (int i = 0; i < args.length; i++) {
            if (args[i].equals("--ball-mass")) ballMass = Double.parseDouble(args[++i]) / 1000.0;
            else if (args[i].equals("--exit-speed")) {
                for (String part : args[++i].split(",")) {
                    String[] kv = part.split(":");
                    if (kv.length == 1) exitSpeeds.put(-1.0, Double.parseDouble(kv[0]));
                    else exitSpeeds.put(Double.parseDouble(kv[0]), Double.parseDouble(kv[1]));
                }
            }
            else if (args[i].equals("--out")) outFile = new File(args[++i]);
            else addFiles(new File(args[i]), files);
        }
        if (files.isEmpty()) {
            System.out.println("Usage: java -cp build/sim SysIdFit [--ball-mass grams] [--exit-speed m/s] [--out file] logs...");
            return;
        }

        List<Log> shooterLogs = new ArrayList<Log>(), supplyLogs = new ArrayList<Log>(), burstLogs = new ArrayList<Log>();
        List<Log> all = new ArrayList<Log>();
        for (File f : files) {
            Log L = read(f);
            if ("1".equals(L.meta.get("aborted")) || L.n < 20) {
                System.out.println("skip (aborted or empty): " + L.name);
                continue;
            }
            String dead = deadEncoder(L);
            if (dead != null) {
                System.out.println("skip (" + dead + " was powered but its encoder never moved - unplugged?): " + L.name);
                continue;
            }
            all.add(L);
            if (L.test.equals("shooter_step")) shooterLogs.add(L);
            else if (L.test.equals("supply_step")) supplyLogs.add(L);
            else if (L.test.equals("burst")) burstLogs.add(L);
            else System.out.println("skip (unknown test '" + L.test + "'): " + L.name);
        }
        System.out.printf(Locale.US, "Logs: %d shooter step, %d supply step, %d burst%n",
                shooterLogs.size(), supplyLogs.size(), burstLogs.size());

        // Start from the previous fit if there is one, so partial refits keep the rest.
        ShooterPlant.Params spec = new ShooterPlant.Params();
        ShooterPlant.Params p = outFile.isFile() ? ShooterPlant.Params.load(outFile) : spec.copy();
        ShooterPlant.Params before = p.copy();
        Set<String> skip = new HashSet<String>();
        List<String> fitted = new ArrayList<String>();

        // ---- timing and battery ----
        double period = fitControlPeriod(all);
        if (!Double.isNaN(period)) { p.controlPeriod = period; fitted.add("controlPeriod"); }
        double window = fitVelWindow(all);
        if (!Double.isNaN(window)) { p.velWindow = window; fitted.add("velWindow"); }
        List<Log> steps = new ArrayList<Log>(shooterLogs);
        steps.addAll(supplyLogs);
        double rb = fitBatteryR(steps);
        if (!Double.isNaN(rb)) { p.rBatt = rb; fitted.add("rBatt"); }

        // ---- shooter motor ----
        if (!shooterLogs.isEmpty()) {
            System.out.println("Fitting shooter motor...");
            final ShooterPlant.Params base = p;
            final List<Log> logs = shooterLogs;
            Fn fn = new Fn() { public double f(double[] x) { return motorCost(logs, applyMotor(base, spec, "shooter", x), true); } };
            double[] x0 = motorStart(p, spec, "shooter");
            double c0 = fn.f(x0);
            double[] x = motorSearch(fn, x0);
            p = applyMotor(p, spec, "shooter", x);
            System.out.printf(Locale.US, "  error %.2f -> %.2f%n", c0, fn.f(x));
            fitted.addAll(prefixed("shooter"));
        }

        // ---- supply motor ----
        if (!supplyLogs.isEmpty()) {
            System.out.println("Fitting supply motor...");
            final ShooterPlant.Params base = p;
            final List<Log> logs = supplyLogs;
            Fn fn = new Fn() { public double f(double[] x) { return motorCost(logs, applyMotor(base, spec, "supply", x), false); } };
            double[] x0 = motorStart(p, spec, "supply");
            double c0 = fn.f(x0);
            double[] x = motorSearch(fn, x0);
            p = applyMotor(p, spec, "supply", x);
            System.out.printf(Locale.US, "  error %.2f -> %.2f%n", c0, fn.f(x));
            fitted.addAll(prefixed("supply"));
        }

        // ---- balls ----
        Replay[] burstAfter = new Replay[burstLogs.size()];
        double[] fronts = new double[burstLogs.size()];
        java.util.Arrays.fill(fronts, Double.NaN);
        if (!burstLogs.isEmpty()) {
            if (Double.isNaN(ballMass) && !p.loaded.contains("ballMass")) {
                System.out.println("Burst logs need the ball weight: add --ball-mass <grams>. Skipping the ball fit.");
                skip.add("ballMass");
            } else {
                if (!Double.isNaN(ballMass)) p.ballMass = ballMass;
                fitted.add("ballMass");
                System.out.println("Fitting ball grip and feeding...");
                final List<Log> logs = burstLogs;
                final Map<Double, Double> exit = exitSpeeds;
                if (exitSpeeds.isEmpty()) {
                    System.out.println("  (no --exit-speed: the fit matches the shooter's speed, but the simulated");
                    System.out.println("   ball exit speed is only an estimate)");
                }
                double[] guess = new double[burstLogs.size()];
                for (int i = 0; i < guess.length; i++) guess[i] = guessFront(burstLogs.get(i), p);
                double c0 = burstCost(logs, p, guess, exit, null);
                // Ball timing makes the error jumpy, so start from several queue slips and keep
                // the best. Each start alternates: every log's ball start distance, then the
                // shared ball numbers.
                double[] x = null;
                double bestCost = Double.MAX_VALUE;
                for (double slip : new double[]{1.0, 0.6, 0.3, 0.15, 0.07, 0.03}) {
                    double[] xs = {Math.log(p.muFly), Math.log(p.muHood), Math.log(slip)};
                    double[] fs = guess.clone();
                    double cost = Double.MAX_VALUE;
                    for (int round = 0; round < 3; round++) {
                        ShooterPlant.Params cur = applyBall(p, xs);
                        for (int i = 0; i < fs.length; i++) fs[i] = bestFront(burstLogs.get(i), cur, exit, fs[i]);
                        final double[] fr = fs.clone();
                        final ShooterPlant.Params base = p;
                        Fn fn = new Fn() { public double f(double[] v) { return burstCost(logs, applyBall(base, v), fr, exit, null); } };
                        xs = minimize(fn, xs, round == 0 ? 0.3 : 0.1, 150);
                        cost = fn.f(xs);
                    }
                    System.out.printf(Locale.US, "  start with queue slip %.2f: error %.2f%n", slip, cost);
                    if (cost < bestCost) {
                        bestCost = cost;
                        x = xs;
                        System.arraycopy(fs, 0, fronts, 0, fs.length);
                    }
                }
                p = applyBall(p, x);
                burstCost(logs, p, fronts, exit, burstAfter);
                System.out.printf(Locale.US, "  error %.2f -> %.2f%n", c0, burstCost(logs, p, fronts, exit, null));
                fitted.add("muFly");
                fitted.add("muHood");
                fitted.add("queueSlip");
            }
        }

        // ---- report ----
        System.out.println();
        System.out.println("FITTED NUMBERS (before -> after):");
        for (String k : fitted) {
            System.out.printf(Locale.US, "  %-20s %12.5g -> %12.5g%n", k, before.get(k), p.get(k));
        }
        for (int i = 0; i < burstLogs.size(); i++) {
            Replay r = burstAfter[i];
            if (r == null || r.exitV == null) continue;
            StringBuilder sb = new StringBuilder();
            for (double v : r.exitV) sb.append(String.format(Locale.US, "%.2f ", v));
            System.out.printf(Locale.US, "  %s: simulated exit speeds %s m/s%n", burstLogs.get(i).name, sb);
        }
        System.out.println();
        System.out.println("Match quality (RMS error, RPM):");
        File plotDir = new File(outFile.getParentFile(), "fit");
        plotDir.mkdirs();
        for (Log L : all) {
            int bi = burstLogs.indexOf(L);
            double front = bi >= 0 ? fronts[bi] : Double.NaN;
            Replay a = replay(L, before, front), b = replay(L, p, front);
            if (a.rpmS == null || b.rpmS == null) continue;
            System.out.printf(Locale.US, "  %-48s shooter %6.1f -> %6.1f   supply %5.1f -> %5.1f%n", L.name,
                    Math.sqrt(mse(a.rpmS, L.rpmS, 0, L.n, null)), Math.sqrt(mse(b.rpmS, L.rpmS, 0, L.n, null)),
                    Math.sqrt(mse(a.rpmP, L.rpmP, 0, L.n, null)), Math.sqrt(mse(b.rpmP, L.rpmP, 0, L.n, null)));
            writePlot(new File(plotDir, L.name.replace(".csv", "") + "_fit.csv"), L, a, b);
        }

        StringBuilder comment = new StringBuilder();
        comment.append("Team 33541 robot numbers fitted by SysIdFit on ").append(new Date()).append('\n');
        comment.append("Logs: ");
        for (Log L : all) comment.append(L.name).append(' ');
        p.save(outFile, comment.toString(), skip);
        System.out.println();
        System.out.println("Saved " + outFile + ". Measured vs simulated speeds are in " + plotDir + " (open in Excel).");
        System.out.println("Next: java -cp build/sim ShooterSim   (tunes the gains for these numbers)");
    }

    /** "shooter" or "supply" if that motor ran at power >= 0.3 for 0.5 s but its encoder never changed. */
    static String deadEncoder(Log L) {
        String[] names = {"shooter", "supply"};
        double[][] power = {L.dS, L.dP}, pos = {L.posS, L.posP};
        for (int m = 0; m < 2; m++) {
            double powered = 0;
            boolean moved = false;
            for (int k = 1; k < L.n; k++) {
                if (Math.abs(nz(power[m][k])) >= 0.3) powered += L.t[k] - L.t[k - 1];
                if (pos[m][k] != pos[m][0]) moved = true;
            }
            if (powered >= 0.5 && !moved) return names[m];
        }
        return null;
    }

    /**
     * Motor fit from several starting mixes of constant friction (coulomb) and friction that
     * grows with speed (viscous): which one dominates differs a lot between mechanisms, and the
     * search can't get from one to the other on its own.
     */
    static double[] motorSearch(Fn fn, double[] x0) {
        double[] best = null;
        double bestF = Double.MAX_VALUE;
        for (double viscous : new double[]{1e-7, 3e-6, 3e-5, 1e-4}) {
            for (double coulombScale : new double[]{1.0, 0.2}) {
                double[] x = x0.clone();
                x[1] = x0[1] + Math.log(coulombScale);
                x[2] = Math.log(viscous + 1e-7);
                x = minimize(fn, x, 0.3, 500);
                x = minimize(fn, x, 0.05, 250);
                double f = fn.f(x);
                if (f < bestF) { bestF = f; best = x; }
            }
        }
        return best;
    }

    static List<String> prefixed(String m) {
        List<String> out = new ArrayList<String>();
        for (String k : MOTOR_KEYS) out.add(m + k);
        return out;
    }

    static void addFiles(File f, List<File> out) {
        if (f.isDirectory()) {
            File[] list = f.listFiles();
            if (list == null) return;
            Arrays.sort(list);
            for (File c : list) addFiles(c, out);
        } else if (f.getName().endsWith(".csv") && !f.getName().endsWith("_fit.csv")) {
            out.add(f);
        }
    }

    static void writePlot(File f, Log L, Replay a, Replay b) throws IOException {
        StringBuilder sb = new StringBuilder();
        sb.append("t,shooterPower,supplyPower,shooterMeasured,shooterSimBefore,shooterSimAfter,")
          .append("supplyMeasured,supplySimBefore,supplySimAfter\n");
        for (int k = 0; k < L.n; k++) {
            sb.append(String.format(Locale.US, "%.4f,%.3f,%.3f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\n",
                    L.t[k], nz(L.dS[k]), nz(L.dP[k]), L.rpmS[k], a.rpmS[k], b.rpmS[k],
                    L.rpmP[k], a.rpmP[k], b.rpmP[k]));
        }
        OutputStream out = new FileOutputStream(f);
        try {
            out.write(sb.toString().getBytes("UTF-8"));
        } finally {
            out.close();
        }
    }
}
