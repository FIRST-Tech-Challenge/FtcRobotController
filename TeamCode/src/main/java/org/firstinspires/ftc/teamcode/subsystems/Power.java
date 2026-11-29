package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;

import java.util.List;

/**
 * Power subsystem: battery voltage and how much current each REV hub is drawing.
 *
 * It only reads; it doesn't move anything. Shown on every test OpMode and Main TeleOp so we can
 * see a low battery (motors get weak below ~11 V, the hub browns out near 7 V) and spot a mechanism
 * that is drawing too much current (a jammed intake, a stalled motor).
 *
 * The hubs (Control Hub + Expansion Hub) are found automatically; no config name needed.
 *
 * Loop speed (11/29): every reading from a hub takes a few milliseconds, and the code waits for each one.
 * A slow loop = the robot reacts late to a button. So:
 *   - The voltages and currents are read at most every READ_INTERVAL_S (the battery doesn't change faster than that)
 *   - useFastReads() + clearReadCache() let an OpMode get ALL the encoder and switch readings of a hub in ONE
 *     reading per loop (the SDK calls this "bulk caching", MANUAL mode). Used by Main TeleOp and Launcher Test.
 */
public class Power {

    // Below this the robot drives noticeably weaker; swap the battery between matches.
    public static final double LOW_BATTERY_VOLTS = 11.5;

    // Read the voltages and currents at most this often (seconds). Each reading slows the loop down a little.
    public static final double READ_INTERVAL_S = 0.5;

    private final List<LynxModule> hubs;
    private final double[] hubVolts;
    private final double[] hubAmps;
    private final ElapsedTime sinceRead = new ElapsedTime();
    private boolean haveReading = false;

    public Power(HardwareMap hardwareMap) {
        hubs = hardwareMap.getAll(LynxModule.class);
        hubVolts = new double[hubs.size()];
        hubAmps = new double[hubs.size()];
    }

    /**
     * Fast reads (bulk caching, MANUAL mode): each hub sends every encoder and switch reading at once, and they're kept
     * until clearReadCache(). The OpMode MUST call clearReadCache() at the top of EVERY loop (INIT loop too), or the
     * encoders and switches look frozen. Doesn't change motor power or anything that moves.
     */
    public void useFastReads() {
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    /** Forget the old readings, so this loop gets fresh ones. Call once at the top of every loop after useFastReads(). */
    public void clearReadCache() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }

    /** Back to the SDK's normal way (every reading asks the hub). Call at the end of an OpMode that used useFastReads(). */
    public void useNormalReads() {
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.OFF);
        }
    }

    /** Read each hub's voltage and current once, if the last reading is older than READ_INTERVAL_S. */
    private void refresh() {
        if (haveReading && sinceRead.seconds() < READ_INTERVAL_S) {
            return;
        }
        for (int i = 0; i < hubs.size(); i++) {
            hubVolts[i] = hubs.get(i).getInputVoltage(VoltageUnit.VOLTS);
            hubAmps[i] = hubs.get(i).getCurrent(CurrentUnit.AMPS);
        }
        haveReading = true;
        sinceRead.reset();
    }

    /** Battery voltage in volts: the lowest reading across the hubs (they share the same battery). */
    public double getBatteryVolts() {
        refresh();
        double lowest = Double.MAX_VALUE;
        for (double volts : hubVolts) {
            lowest = Math.min(lowest, volts);
        }
        return hubs.isEmpty() ? 0.0 : lowest;
    }

    /** Total current in amps drawn through all hubs (motors, servos and sensors together). */
    public double getTotalAmps() {
        refresh();
        double total = 0.0;
        for (double amps : hubAmps) {
            total += amps;
        }
        return total;
    }

    /** True when the battery is getting low. */
    public boolean isBatteryLow() {
        return getBatteryVolts() < LOW_BATTERY_VOLTS;
    }

    /** Nothing to stop; here so Robot can treat every subsystem the same. */
    public void stop() {
    }

    /** Show this subsystem's status on the Driver Station. */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Battery (V)", "%.2f%s", getBatteryVolts(), isBatteryLow() ? "  LOW - swap battery" : "");
        telemetry.addData("Current (A) total", "%.2f", getTotalAmps());
        for (int i = 0; i < hubs.size(); i++) {
            telemetry.addData("  " + hubs.get(i).getDeviceName(), "%.2f V  %.2f A", hubVolts[i], hubAmps[i]);
        }
    }
}
