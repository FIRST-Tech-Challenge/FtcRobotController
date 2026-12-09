package org.firstinspires.ftc.teamcode.aim;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import static org.firstinspires.ftc.teamcode.aim.AimConfig.*;

/**
 * Calibration points saved from the Auto Aim TeleOp.
 *
 * Workflow: stand at a spot, nudge the flywheel speed (dpad up/down) and turret angle (dpad
 * left/right) until shots go in, then press Y. That point is merged into two tables, indexed by
 * distance to the goal:
 *   SPEED_BIAS_TABLE  - speed multiplier (more = more rpm)
 *   TURRET_TRIM_TABLE - turret angle offset in degrees (+ = aim more to the LEFT)
 * Both tables are written to FILE_NAME on the robot and loaded every time the auto aim starts, so
 * the next run already uses them. To make them permanent in the code, copy the lines the TeleOp
 * shows (or the file) into AimConfig.
 */
public class AimCalibration {

    public static final String FILE_NAME = "aim_calibration.csv";

    public static File file() {
        return new File(AppUtil.ROOT_FOLDER, FILE_NAME);   // /sdcard/FIRST/aim_calibration.csv
    }

    /** Value of a {distance, value} table at distance d, linear between rows. 0 if the table is empty. */
    public static double interpOrZero(double[][] table, double d) {
        return table.length == 0 ? 0 : ShotModel.interp(table, d);
    }

    /**
     * Put {d, value} into the table: rows within CAL_MERGE_DISTANCE_IN of d are replaced, the rest
     * are kept, and the result is sorted by distance.
     */
    public static double[][] merge(double[][] table, double d, double value) {
        List<double[]> rows = new ArrayList<>();
        for (double[] r : table) if (Math.abs(r[0] - d) > CAL_MERGE_DISTANCE_IN) rows.add(r.clone());
        rows.add(new double[]{d, value});
        Collections.sort(rows, (a, b) -> Double.compare(a[0], b[0]));
        return rows.toArray(new double[0][]);
    }

    /** Remove the row nearest d (within CAL_MERGE_DISTANCE_IN). */
    public static double[][] removeNear(double[][] table, double d) {
        List<double[]> rows = new ArrayList<>();
        for (double[] r : table) if (Math.abs(r[0] - d) > CAL_MERGE_DISTANCE_IN) rows.add(r.clone());
        return rows.toArray(new double[0][]);
    }

    /** Load both tables from the file into AimConfig. Returns a status message. */
    public static String load() {
        File f = file();
        if (!USE_SAVED_CALIBRATION) return "saved calibration OFF (AimConfig.USE_SAVED_CALIBRATION)";
        if (!f.exists()) return "no saved calibration yet: using AimConfig tables";
        List<double[]> speed = new ArrayList<>(), turret = new ArrayList<>();
        try (BufferedReader in = new BufferedReader(new FileReader(f))) {
            String line;
            while ((line = in.readLine()) != null) {
                String[] p = line.trim().split(",");
                if (p.length != 3) continue;
                double d = Double.parseDouble(p[1]), v = Double.parseDouble(p[2]);
                if (p[0].equals("speed")) speed.add(new double[]{d, v});
                else if (p[0].equals("turret")) turret.add(new double[]{d, v});
            }
        } catch (IOException | NumberFormatException e) {
            return "could not read " + f + ": " + e.getMessage() + " (using AimConfig tables)";
        }
        if (!speed.isEmpty()) SPEED_BIAS_TABLE = speed.toArray(new double[0][]);
        TURRET_TRIM_TABLE = turret.toArray(new double[0][]);
        return String.format(Locale.US, "loaded %d speed + %d turret points from %s",
                speed.size(), turret.size(), f);
    }

    /** Write both tables from AimConfig to the file. Returns a status message. */
    public static String save() {
        File f = file();
        try (FileWriter out = new FileWriter(f)) {
            out.write("# type,distance_in,value   (speed = multiplier, turret = degrees, + = left)\n");
            for (double[] r : SPEED_BIAS_TABLE)
                out.write(String.format(Locale.US, "speed,%.1f,%.4f\n", r[0], r[1]));
            for (double[] r : TURRET_TRIM_TABLE)
                out.write(String.format(Locale.US, "turret,%.1f,%.2f\n", r[0], r[1]));
        } catch (IOException e) {
            return "SAVE FAILED: " + e.getMessage();
        }
        return "saved to " + f;
    }

    /** A table as Java source, ready to paste into AimConfig. */
    public static String asJava(double[][] table) {
        StringBuilder sb = new StringBuilder("{");
        for (int i = 0; i < table.length; i++) {
            if (i > 0) sb.append(", ");
            sb.append(String.format(Locale.US, "{%.0f, %.3f}", table[i][0], table[i][1]));
        }
        return sb.append("}").toString();
    }
}
