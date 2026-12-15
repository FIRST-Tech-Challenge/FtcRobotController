import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.HashSet;
import java.util.Locale;
import java.util.Properties;
import java.util.Set;

/**
 * Physics of the team 33541 shooter, supply and balls. Shared by ShooterSim (tunes the gains)
 * and SysIdFit (fits these numbers to logs recorded on the robot).
 *
 * Motor model (goBILDA 5203, per motor):
 *   k       = power * volts / 12 - speed / freeSpeed
 *   torque  = stallTorque * k - coulomb * sign(speed) - viscous * speed
 *   current = stallCurrent * k
 * With FLOAT the motor can't brake: at power 0, or whenever it spins faster than the power
 * asks for, it coasts (only friction acts). With BRAKE it brakes (k < 0).
 */
public class ShooterPlant {

    /**
     * Every number the physics uses. Defaults are goBILDA specs and estimates; SysIdFit
     * replaces them with values fitted to the real robot and saves them in robot.properties.
     */
    public static class Params {
        // ---- Shooter: 5203 1:1 (6000 RPM), chained 1:1 to the flywheel ----
        public double shooterStallTorque = 0.1442;            // N*m at 12 V (spec)
        public double shooterStallCurrent = 9.2;              // A at 12 V (spec)
        public double shooterFreeRpm = 6000;                  // spec
        public double shooterJ = 7.5e-5;                      // kg*m^2: flywheel 5.51e-5 + rest (ASSUMED)
        public double shooterCoulomb = 0.1442 * 0.25 / 9.2;   // N*m friction (spec free current)
        public double shooterViscous = 0;                     // N*m per rad/s
        public double shooterFloat = 1;                       // 1 = FLOAT at power 0
        public double flywheelR = 0.030;                      // m
        public double shooterTicksPerRev = 28;
        // ---- Supply: 5203 5.2:1 (1150 RPM), 48 mm Gecko wheels ----
        public double supplyStallTorque = 0.775;
        public double supplyStallCurrent = 9.2;
        public double supplyFreeRpm = 1150;
        public double supplyJ = 1.5e-4;                       // (ASSUMED)
        public double supplyCoulomb = 0.775 * 0.25 / 9.2;
        public double supplyViscous = 0;
        public double supplyFloat = 0;                        // BRAKE
        public double supplyR = 0.024;
        public double supplyTicksPerRev = 145.1;
        // ---- Ball ----
        public double ballR = 2.8 * 0.0254 / 2;
        public double ballMass = 0.045;                       // kg (ASSUMED until weighed)
        public double compression = 0.1 * 0.0254;
        public double stiffness = 6000;                       // N/m (ASSUMED)
        public double muFly = 0.6, muSupply = 0.9, muHood = 0.35; // (ASSUMED)
        public double overlap = 0.020;  // m travelled touching supply AND flywheel (ASSUMED)
        public double path = 0.066;     // m travelled touching the flywheel (ASSUMED)
        public double slipV = 0.05;     // m/s, friction smoothing
        public double queueTorque = 0.01; // N*m on the supply while it pushes the queue
        public double queueSlip = 1.0;    // queue speed / supply wheel surface speed
        // ---- Battery and robot ----
        public double vBatt = 12.6, rBatt = 0.12, otherAmps = 2.0, intakeAmps = 3.0;
        public double controlPeriod = 0.012;  // s, robot loop time
        public double velWindow = 0.025;      // s, hub velocity measurement window

        /** Keys that came from a file (so callers know what was measured). */
        public final Set<String> loaded = new HashSet<String>();

        public Params copy() {
            Params p = new Params();
            try {
                for (Field f : fields()) f.setDouble(p, f.getDouble(this));
            } catch (IllegalAccessException e) {
                throw new RuntimeException(e);
            }
            p.loaded.addAll(loaded);
            return p;
        }

        public static Params load(File file) throws IOException {
            Properties props = new Properties();
            InputStream in = new FileInputStream(file);
            try {
                props.load(in);
            } finally {
                in.close();
            }
            Params p = new Params();
            try {
                for (Field f : fields()) {
                    String v = props.getProperty(f.getName());
                    if (v != null) {
                        f.setDouble(p, Double.parseDouble(v.trim()));
                        p.loaded.add(f.getName());
                    }
                }
            } catch (IllegalAccessException e) {
                throw new RuntimeException(e);
            }
            return p;
        }

        /** Writes every value except the names in skip (left out so readers keep their defaults). */
        public void save(File file, String comment, Set<String> skip) throws IOException {
            StringBuilder sb = new StringBuilder();
            for (String line : comment.split("\n")) sb.append("# ").append(line).append('\n');
            try {
                for (Field f : fields()) {
                    if (skip.contains(f.getName())) continue;
                    sb.append(f.getName()).append('=')
                      .append(String.format(Locale.US, "%.6g", f.getDouble(this))).append('\n');
                }
            } catch (IllegalAccessException e) {
                throw new RuntimeException(e);
            }
            OutputStream out = new FileOutputStream(file);
            try {
                out.write(sb.toString().getBytes("UTF-8"));
            } finally {
                out.close();
            }
        }

        public double get(String name) {
            try {
                return Params.class.getField(name).getDouble(this);
            } catch (Exception e) {
                throw new IllegalArgumentException(name);
            }
        }

        public void set(String name, double value) {
            try {
                Params.class.getField(name).setDouble(this, value);
            } catch (Exception e) {
                throw new IllegalArgumentException(name);
            }
        }

        static Field[] fields() {
            java.util.List<Field> out = new java.util.ArrayList<Field>();
            for (Field f : Params.class.getFields()) {
                if (f.getType() == double.class && !Modifier.isStatic(f.getModifiers())) out.add(f);
            }
            return out.toArray(new Field[0]);
        }
    }

    public final Params p;

    // ---- State ----
    public double t = 0;
    public double ws = 0, wp = 0;     // shooter / supply speed, rad/s
    public double posS = 0, posP = 0; // rad
    public double vb;                 // battery voltage
    // Forces of the current step (forces() fills them, integrate() uses them; callers may add).
    public double torqueS, torqueP;
    // Motor currents of the last step, A
    public double shooterCurrent, supplyCurrent;

    // ---- Balls ----
    public static final int MAX_BALLS = 16;
    public final int[] state = new int[MAX_BALLS];      // 0 waiting, 1 in contact, 2 gone
    public final double[] s = new double[MAX_BALLS];    // distance along the flywheel, m
    public final double[] v = new double[MAX_BALLS];    // ball speed, m/s
    public final double[] wb = new double[MAX_BALLS];   // ball spin, rad/s
    public final double[] exitV = new double[MAX_BALLS];
    public final double[] exitT = new double[MAX_BALLS];
    public int injected = 0, shots = 0;
    /** Queue: the next ball's distance to where it starts touching the flywheel (negative = gap), m. */
    public double front = -0.003;

    private final double ballI, normal;

    public ShooterPlant(Params params) {
        p = params;
        vb = p.vBatt;
        ballI = (2.0 / 3.0) * p.ballMass * p.ballR * p.ballR;   // hollow ball (ASSUMED)
        normal = p.stiffness * p.compression;
    }

    public boolean anyContact() {
        for (int i = 0; i < injected; i++) if (state[i] == 1) return true;
        return false;
    }

    /** A ball starts touching the flywheel now, moving at speed vIn. Returns its index. */
    public int inject(double vIn) {
        int i = injected++;
        state[i] = 1;
        s[i] = 0;
        v[i] = vIn;
        wb[i] = 0;
        return i;
    }

    /**
     * The supply pushes the queued balls (touching each other) towards the flywheel; the front
     * one starts touching it when front reaches 0. Call between forces() and integrate().
     * @param balls how many balls were loaded
     */
    public void feedQueue(double dt, int balls) {
        double vp = supplySurfaceSpeed();
        if (injected >= balls || vp <= 0) return;
        int nb = injected;
        boolean prevIn = nb > 0 && state[nb - 1] == 1;
        double limit = prevIn ? s[nb - 1] - 2 * p.ballR : 0;   // can't pass the ball ahead
        front = Math.min(front + vp * p.queueSlip * dt, limit);
        torqueP -= p.queueTorque;
        if (front >= 0 && (!prevIn || s[nb - 1] >= 2 * p.ballR)) {
            inject(vp);
            front -= 2 * p.ballR;
        }
    }

    /** Supply surface speed, m/s. */
    public double supplySurfaceSpeed() {
        return wp * p.supplyR;
    }

    /**
     * First half of a step: motor torques, battery voltage, ball forces and ball motion.
     * @param vOverride battery voltage to use (e.g. logged on the robot), or NaN to model it
     */
    public void forces(double dt, double dS, double dP, double intake, double vOverride) {
        double volts = Double.isNaN(vOverride) ? vb : vOverride;
        double freeS = p.shooterFreeRpm * 2 * Math.PI / 60;
        double freeP = p.supplyFreeRpm * 2 * Math.PI / 60;

        double kS = drive(dS, volts, ws / freeS, p.shooterFloat > 0.5);
        double kP = drive(dP, volts, wp / freeP, p.supplyFloat > 0.5);
        torqueS = p.shooterStallTorque * kS - p.shooterCoulomb * Math.signum(ws) - p.shooterViscous * ws;
        torqueP = p.supplyStallTorque * kP - p.supplyCoulomb * Math.signum(wp) - p.supplyViscous * wp;
        shooterCurrent = p.shooterStallCurrent * kS;
        supplyCurrent = p.supplyStallCurrent * kP;
        double amps = shooterCurrent * dS + supplyCurrent * dP + p.otherAmps + p.intakeAmps * Math.abs(intake);
        vb = Double.isNaN(vOverride) ? p.vBatt - p.rBatt * amps : vOverride;

        double vf = ws * p.flywheelR, vp = wp * p.supplyR;
        for (int i = 0; i < injected; i++) {
            if (state[i] != 1) continue;
            double uf = vf - (v[i] + wb[i] * p.ballR);
            double ff = p.muFly * normal * Math.tanh(uf / p.slipV);
            double fp = 0, fh = 0;
            if (s[i] < p.overlap) {
                double up = vp - (v[i] - wb[i] * p.ballR);
                fp = p.muSupply * normal * Math.tanh(up / p.slipV);
            } else {
                double uh = -(v[i] - wb[i] * p.ballR);
                fh = p.muHood * normal * Math.tanh(uh / p.slipV);
            }
            v[i] += (ff + fp + fh) / p.ballMass * dt;
            wb[i] += p.ballR * (ff - fp - fh) / ballI * dt;
            torqueS -= ff * p.flywheelR;
            torqueP -= fp * p.supplyR;
            s[i] += Math.max(v[i], 0) * dt;
            if (s[i] >= p.path) {
                state[i] = 2;
                exitV[shots] = v[i];
                exitT[shots] = t;
                shots++;
            }
        }
    }

    /**
     * Fraction of stall the motor drives with. In FLOAT the hub can't push current backwards
     * through the motor, so when the motor turns faster than the power asks for (or the power
     * is 0) it coasts instead of braking. In BRAKE it brakes.
     */
    static double drive(double power, double volts, double speedFraction, boolean floatMode) {
        double k = power * volts / 12 - speedFraction;
        if (floatMode && (power == 0 || k * power < 0)) return 0;
        return k;
    }

    /** Second half of a step: spin the wheels and advance time. */
    public void integrate(double dt) {
        ws += torqueS / p.shooterJ * dt;
        wp += torqueP / p.supplyJ * dt;
        posS += ws * dt;
        posP += wp * dt;
        t += dt;
    }

    public void step(double dt, double dS, double dP, double intake, double vOverride) {
        forces(dt, dS, dP, intake, vOverride);
        integrate(dt);
    }

    public double shooterRpm() {
        return ws * 60 / (2 * Math.PI);
    }

    public double supplyRpm() {
        return wp * 60 / (2 * Math.PI);
    }

    public long shooterTicks() {
        return (long) Math.floor(posS / (2 * Math.PI) * p.shooterTicksPerRev);
    }

    public long supplyTicks() {
        return (long) Math.floor(posP / (2 * Math.PI) * p.supplyTicksPerRev);
    }
}
