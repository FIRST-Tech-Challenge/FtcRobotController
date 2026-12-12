package org.firstinspires.ftc.teamcode.methods;

import com.qualcomm.robotcore.hardware.*;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Tests.VolleyConsistencyTest;

import java.io.File;
import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Runs the real VolleyConsistencyTest OpMode end to end (12 volleys, labels, files)
 * against simulated motors, LED and gamepads in real time (~10 ms loops).
 * Physics are a crude first-order flywheel plus a four-ball tunnel; this checks the
 * OpMode's flow, logging and LED cues, not the robot's real behavior.
 */
public final class VolleyConsistencySim {
    /** The OpMode's default INIT flywheel target. */
    private static final double BASE = VolleyConsistencyTest.DEFAULT_FLYWHEEL_TARGET;
    static void check(boolean ok, String message) { if (!ok) throw new AssertionError(message); }

    static final class Map2 extends HardwareMap {
        final Map<String, HardwareDevice> devices = new HashMap<>();
        Map2() { super(null, null); }
        void add(String name, HardwareDevice d) { devices.put(name, d); super.put(name, d); }
        @Override public <T> T get(Class<? extends T> type, String name) {
            HardwareDevice d = devices.get(name);
            if (d == null) throw new IllegalArgumentException("No device " + name);
            return type.cast(d);
        }
    }

    // ----- simulated physics -----
    static double battery = 12.6, fPower, tPower, iPower, f;   // f = true flywheel ticks/s
    static double dipRemaining, flywheelPosition;
    static final List<Double> balls = new ArrayList<>();
    static final List<Double> contactSpeeds = new ArrayList<>();
    static final List<Double> ledPositions = new ArrayList<>();

    static double transferSpeed() {
        return Math.max(0, (tPower * battery - Transfer.KS) / Transfer.KV);
    }

    static void step(double dt) {
        if (dt <= 0 || dt > .1) return;
        double move = transferSpeed() * dt;
        for (int i = 0; i < balls.size(); i++) balls.set(i, balls.get(i) - move);
        if (!balls.isEmpty() && balls.get(0) <= 0) {
            contactSpeeds.add(f); balls.remove(0); dipRemaining += 120;
        }
        if (dipRemaining > 0) {
            double d = Math.min(dipRemaining, 120 * dt / .030); f -= d; dipRemaining -= d;
        }
        double volts = fPower * battery;
        f += (volts - Launcher.KS - Launcher.KV * f) / (Launcher.KV * 1.3) * dt;
        f = Math.max(0, f);
        flywheelPosition -= f * dt;
    }

    static DcMotorEx motor(String name, java.util.function.DoubleSupplier velocity, java.util.function.DoubleConsumer power) {
        final DcMotor.RunMode[] mode = {DcMotor.RunMode.RUN_WITHOUT_ENCODER};
        return (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(), new Class<?>[]{DcMotorEx.class},
                (proxy, m, a) -> {
                    switch (m.getName()) {
                        case "setMode": mode[0] = (DcMotor.RunMode) a[0]; return null;
                        case "getMode": return mode[0];
                        case "setDirection": case "setZeroPowerBehavior": return null;
                        case "setPower": power.accept((double) a[0]); return null;
                        case "getPower": return 0.0;
                        case "getVelocity": return velocity.getAsDouble();
                        case "getCurrentPosition": return name.equals("fWheel") ? (int)Math.round(flywheelPosition) : 0;
                        case "getDeviceName": case "getConnectionInfo": return name;
                        case "getManufacturer": return HardwareDevice.Manufacturer.Other;
                        case "hashCode": return System.identityHashCode(proxy);
                        case "equals": return proxy == a[0];
                        default: throw new AssertionError("Unexpected motor API: " + m);
                    }
                });
    }

    static Servo servo(String name, java.util.function.DoubleConsumer position) {
        return (Servo) Proxy.newProxyInstance(Servo.class.getClassLoader(), new Class<?>[]{Servo.class},
                (proxy, m, a) -> {
                    switch (m.getName()) {
                        case "setPosition": position.accept((double) a[0]); return null;
                        case "getPosition": return 0.0;
                        case "getDeviceName": case "getConnectionInfo": return name;
                        case "getManufacturer": return HardwareDevice.Manufacturer.Other;
                        case "hashCode": return System.identityHashCode(proxy);
                        case "equals": return proxy == a[0];
                        default: throw new AssertionError("Unexpected servo API: " + m);
                    }
                });
    }

    static Object defaultFor(Class<?> t) {
        if (t == boolean.class) return false;
        if (t == int.class) return 0;
        if (t == long.class) return 0L;
        if (t == double.class) return 0.0;
        return null;
    }

    static final class Sim extends VolleyConsistencyTest {
        final File dir;
        Sim(File dir) { this.dir = dir; }
        @Override protected File storageDirectory() { return dir; }
    }

    static String phase(VolleyConsistencyTest op) throws Exception {
        Field fld = VolleyConsistencyTest.class.getDeclaredField("phase");
        fld.setAccessible(true);
        return String.valueOf(fld.get(op));
    }

    static final Gamepad pad1 = new Gamepad(), pad2 = new Gamepad();

    static long lastNs;
    static void tick(VolleyConsistencyTest op) throws Exception {
        long now = System.nanoTime();
        step((now - lastNs) / 1e9);
        lastNs = now;
        op.gamepad1.copy(pad1);
        op.gamepad2.copy(pad2);
        op.loop();
        Thread.sleep(10);
    }

    /** Press a G2 button for one loop, then release it for one loop. */
    static void press(VolleyConsistencyTest op, String button) throws Exception {
        Field b = Gamepad.class.getField(button);
        b.setBoolean(pad2, true); tick(op);
        b.setBoolean(pad2, false); tick(op);
    }

    public static void main(String[] args) throws Exception {
        faultShutdown();
        pacedValidation();
        ballId();
        speedSweep();
    }

    /** Faulted recovery and failed logging must stop the flywheel as well as feeding. */
    static void faultShutdown() throws Exception {
        File dir = Files.createTempDirectory("volley-sim-fault").toFile();
        Sim op = startOp(dir, 0);
        press(op, "a");
        Field shootingField = VolleyConsistencyTest.class.getDeclaredField("shooting");
        shootingField.setAccessible(true);
        ShootingCoordinator shooting = (ShootingCoordinator) shootingField.get(op);
        Field feedField = ShootingCoordinator.class.getDeclaredField("feed");
        feedField.setAccessible(true);
        ((SynchronizedFeed) feedField.get(shooting)).abort("simulated recovery fault");
        tick(op);
        check(phase(op).equals("COMPLETE") && fPower == 0 && tPower == 0 && iPower == 0,
                "Recovery fault ends run and stops every shooting motor");
        tick(op);
        check(fPower == 0, "Faulted flywheel stays off");
        op.stop();
        check(Files.readString(outputs(dir)[1].toPath()).contains("simulated recovery fault"),
                "Partial report preserves recovery fault");
        check(Files.readAllLines(outputs(dir)[0].toPath()).size() == 1,
                "Fault does not fabricate ball labels");

        dir = Files.createTempDirectory("volley-sim-storage-fault").toFile();
        op = startOp(dir, 0);
        Field samplesField = VolleyConsistencyTest.class.getDeclaredField("samples");
        samplesField.setAccessible(true);
        ((java.io.BufferedWriter) samplesField.get(op)).close();
        tick(op);
        check(phase(op).equals("COMPLETE") && fPower == 0 && tPower == 0 && iPower == 0,
                "Storage fault ends run and stops every shooting motor");
        op.stop();
        System.out.println("Volley recovery/storage fault shutdown and partial report checks passed");
    }

    static int column(List<String> rows, String name) {
        int i = Arrays.asList(rows.get(0).split(",")).indexOf(name);
        check(i >= 0, "balls.csv has column " + name + ": " + rows.get(0));
        return i;
    }

    static double appliedTarget(Sim op) throws Exception {
        Field fld = VolleyConsistencyTest.class.getDeclaredField("launcher");
        fld.setAccessible(true);
        return ((Launcher) fld.get(op)).getTargetVelocity();
    }

    /** SPEED SWEEP: base target always SHORT, +20 always HIT, +40 always LONG. */
    static void speedSweep() throws Exception {
        File dir = Files.createTempDirectory("volley-sim-speed").toFile();
        Sim op = startOp(dir, 3);   // D-pad RIGHT three times selects SPEED SWEEP
        int volleys = 0;
        int[] perTarget = new int[3];
        while (!phase(op).equals("COMPLETE") && volleys < 20) {
            fire(op);
            double target = appliedTarget(op);
            int k = (int) Math.round((target - BASE) / 20);
            check(k >= 0 && k <= 2 && Math.abs(target - (BASE + 20 * k)) < 1e-9, "Target is base, +20 or +40: " + target);
            perTarget[k]++;
            String label = k == 0 ? "dpad_down" : k == 1 ? "a" : "dpad_up";
            for (int b = 0; b < 4; b++) press(op, label);
            press(op, "y");
            volleys++;
        }
        check(volleys == 12, "SPEED SWEEP runs 12 volleys, ran " + volleys);
        check(perTarget[0] == 4 && perTarget[1] == 4 && perTarget[2] == 4,
                "Each target used 4 times: " + Arrays.toString(perTarget));
        op.stop();
        File[] out = outputs(dir);
        List<String> rows = Files.readAllLines(out[0].toPath());
        int tcol = column(rows, "flywheel_target"), lcol = column(rows, "label");
        for (String r : rows.subList(1, rows.size())) {
            String[] c = r.split(",");
            String expected = c[tcol].equals(String.valueOf((int) BASE)) ? "SHORT" : c[tcol].equals(String.valueOf((int) BASE + 20)) ? "HIT" : "LONG";
            check(c[lcol].equals(expected), "flywheel_target column matches the applied target: " + r);
        }
        String rep = new String(Files.readAllBytes(out[1].toPath()));
        check(rep.contains("TARGET+0, " + (int) BASE + ", 0/16, 16, 0, 0, 0") && rep.contains("TARGET+20, " + ((int) BASE + 20) + ", 16/16, 0, 0, 0, 0")
                        && rep.contains("TARGET+40, " + ((int) BASE + 40) + ", 0/16, 0, 16, 0, 0"),
                "Report shows outcome by target:\n" + rep);
        System.out.println(rep.substring(rep.indexOf("Outcome by condition"), rep.indexOf("Per-ball rows")).trim());
        System.out.println("SPEED SWEEP plan simulation: balanced targets, pre-spin, per-target outcomes and report passed");
    }

    /** Fresh OpMode with simulated hardware; spins the flywheel up and leaves it in LOAD. */
    static Sim startOp(File dir, int planPresses) throws Exception {
        fPower = tPower = iPower = f = dipRemaining = 0;
        balls.clear(); contactSpeeds.clear(); ledPositions.clear();
        Map2 map = new Map2();
        map.add("fWheel", motor("fWheel", () -> -Math.round(f / 20.0) * 20.0, p -> fPower = p));
        map.add("LaunchMech", motor("LaunchMech", () -> Math.round(transferSpeed() / 20.0) * 20.0, p -> tPower = p));
        map.add("Intake", motor("Intake", () -> 0.0, p -> iPower = p));
        map.add("Ramp", servo("Ramp", p -> { }));
        map.add("led", servo("led", ledPositions::add));
        VoltageSensor v = (VoltageSensor) Proxy.newProxyInstance(VoltageSensor.class.getClassLoader(),
                new Class<?>[]{VoltageSensor.class}, (proxy, m, a) -> {
                    switch (m.getName()) {
                        case "getVoltage": return battery;
                        case "getDeviceName": case "getConnectionInfo": return "battery";
                        case "getManufacturer": return HardwareDevice.Manufacturer.Other;
                        case "hashCode": return System.identityHashCode(proxy);
                        case "equals": return proxy == a[0];
                        default: throw new AssertionError("Unexpected voltage API: " + m);
                    }
                });
        map.add("battery", v);
        map.voltageSensor.put("battery", v);

        Sim op = new Sim(dir);
        op.hardwareMap = map;
        op.gamepad1 = new Gamepad();
        op.gamepad2 = new Gamepad();
        op.telemetry = (Telemetry) Proxy.newProxyInstance(Telemetry.class.getClassLoader(),
                new Class<?>[]{Telemetry.class}, (proxy, m, a) -> defaultFor(m.getReturnType()));

        op.init();
        for (int i = 0; i < planPresses; i++) {
            pad1.dpad_right = true; op.gamepad1.copy(pad1); op.init_loop();
            pad1.dpad_right = false; op.gamepad1.copy(pad1); op.init_loop();
        }
        op.init_loop();
        op.start();
        lastNs = System.nanoTime();
        f = 0;
        // Spin up
        for (int i = 0; i < 300 && f < 1380; i++) tick(op);
        check(f > 1350, "Flywheel spins up in simulation: " + f);
        return op;
    }

    static File[] outputs(File dir) {
        File[] files = dir.listFiles();
        check(files != null && files.length == 3, "Three output files written");
        File ballsCsv = null, report = null, samples = null;
        for (File file : files) {
            if (file.getName().endsWith("-balls.csv")) ballsCsv = file;
            else if (file.getName().endsWith("-report.txt")) report = file;
            else samples = file;
        }
        return new File[]{ballsCsv, report, samples};
    }

    /** Fires one volley; returns the true contact speeds. Leaves the OpMode in LABEL. */
    static List<Double> fire(Sim op) throws Exception {
        check(phase(op).equals("LOAD"), "Expected LOAD before volley, got " + phase(op));
        balls.clear();
        for (int i = 0; i < 4; i++) balls.add(80.0 + 274.0 * i);   // tightly packed tunnel
        int before = contactSpeeds.size();
        press(op, "a");
        int loops = 0;
        while (phase(op).equals("FEEDING") && loops++ < 800) tick(op);
        check(phase(op).equals("LABEL"), "Volley ends by itself and asks for labels, got " + phase(op));
        return new ArrayList<>(contactSpeeds.subList(before, contactSpeeds.size()));
    }

    static void pacedValidation() throws Exception {
        File dir = Files.createTempDirectory("volley-sim").toFile();
        Sim op = startOp(dir, 0);
        int volleys = 0;
        List<List<Double>> perVolley = new ArrayList<>();
        while (!phase(op).equals("COMPLETE") && volleys < 20) {
            perVolley.add(fire(op));
            press(op, "a"); press(op, "dpad_down"); press(op, "a");
            press(op, "b"); press(op, "left_bumper");                     // undo the MISS
            press(op, "dpad_right");
            press(op, "y");
            volleys++;
        }
        check(volleys == 12, "Default plan runs 12 volleys, ran " + volleys);
        op.stop();

        File[] out = outputs(dir);
        File ballsCsv = out[0], report = out[1], samples = out[2];
        List<String> rows = Files.readAllLines(ballsCsv.toPath());
        check(rows.size() == 1 + 48, "48 labeled ball rows, got " + (rows.size() - 1));
        check(rows.get(1).contains(",HIT,") && rows.get(2).contains(",SHORT,") && rows.get(4).contains(",RIGHT,"),
                "Labels recorded in order with undo applied: " + rows.get(4));
        int undetected = 0;
        for (String r : rows.subList(1, rows.size())) if (r.split(",")[8].equals("false")) undetected++;
        check(undetected == 0, "Every simulated ball was detected, missing " + undetected);
        String rep = new String(Files.readAllBytes(report.toPath()));
        check(rep.contains("PACED-" + (int) SynchronizedFeed.TRANSFER_TARGET + ", 12/12, 0/12, 12/12, 0/12, 24/48") && !rep.contains("CONT-"),
                "Report summarises paced validation by ball:\n" + rep);
        List<String> sampleRows = Files.readAllLines(samples.toPath());
        check(sampleRows.size() > 500, "Per-loop CSV written: " + sampleRows.size());
        check(ledPositions.contains(1.0) && ledPositions.contains(0.277) && ledPositions.contains(0.611),
                "LED shows feed start and shot colors");

        int modeColumn = column(rows, "mode");
        for (String row : rows.subList(1, rows.size()))
            check(row.split(",")[modeColumn].equals("PACED"), "Every volley uses paced feeding");
        for (List<Double> speeds : perVolley) {
            check(speeds.size() == 4, "Every paced volley fires four balls");
            for (double speed : speeds) check(Math.abs(speed - BASE) <= 25,
                    "Paced contact occurs at recovered true speed: " + speed);
        }
        System.out.println("Volley Consistency Test simulation: 12 volleys, labels, undo, LED cues and files passed");
    }

    /** Independent copy of the documented load order: entry k = ball number that fires k-th. */
    static final int[][] ORDER = {{1, 2, 4, 3}, {2, 3, 1, 4}, {3, 4, 2, 1}, {4, 1, 3, 2}};

    /** BALL ID plan: ball #3 always lands SHORT; every other ball hits. */
    static void ballId() throws Exception {
        File dir = Files.createTempDirectory("volley-sim-id").toFile();
        Sim op = startOp(dir, 2);   // D-pad RIGHT twice selects BALL ID
        int volleys = 0;
        while (!phase(op).equals("COMPLETE") && volleys < 20) {
            List<Double> speeds = fire(op);
            check(speeds.size() == 4, "Four balls fired");
            int[] order = ORDER[volleys % 4];
            for (int k = 0; k < 4; k++) press(op, order[k] == 3 ? "dpad_down" : "a");
            press(op, "y");
            volleys++;
        }
        check(volleys == 12, "BALL ID plan runs 12 volleys, ran " + volleys);
        op.stop();
        File[] out = outputs(dir);
        List<String> rows = Files.readAllLines(out[0].toPath());
        int idcol = column(rows, "ball_id");
        int[][] positionCount = new int[5][4];
        for (String r : rows.subList(1, rows.size())) {
            String[] c = r.split(",");
            int id = Integer.parseInt(c[idcol]), pos = Integer.parseInt(c[5]) - 1;
            positionCount[id][pos]++;
            check(c[6].equals(id == 3 ? "SHORT" : "HIT"), "Ball number matches its label: " + r);
        }
        for (int id = 1; id <= 4; id++)
            for (int pos = 0; pos < 4; pos++)
                check(positionCount[id][pos] == 3, "Ball #" + id + " fires 3x from position " + (pos + 1));
        String rep = new String(Files.readAllBytes(out[1].toPath()));
        check(rep.contains("#3, 0/12, 12, 0") && rep.contains("#1, 12/12, 0, 0") && rep.contains("#4, 12/12, 0, 0"),
                "Report blames ball #3:\n" + rep);
        check(rep.contains("PACED-" + (int) SynchronizedFeed.TRANSFER_TARGET + ", 9/12, 9/12, 9/12, 9/12, 36/48"),
                "Report shows no position effect when one ball is bad:\n" + rep);
        System.out.println(rep.substring(rep.indexOf("By ball number"), rep.indexOf("Per-ball rows")).trim());
        System.out.println("BALL ID plan simulation: balanced load order, per-ball attribution and report passed");
    }
}
