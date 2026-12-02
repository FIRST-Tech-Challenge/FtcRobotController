package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * The tuner's own log (user, room #3693 and Nov 27 evening): every step's raw pod counts at start and end,
 * what was calculated from them, and every save or rejection with its reason. Each line goes to the robot
 * log (tag PedroCal), to FIRST/team3861/autotune-log.txt on the Control Hub (kept across restarts), and to
 * the tuner page, which shows the most recent lines.
 */
final class ThreeWheelLog {
    private static final int KEEP = 60;
    private static final List<String> lines = new ArrayList<>();

    private ThreeWheelLog() {}

    static synchronized void add(String format, Object... args) {
        String text = String.format(Locale.ROOT, format, args);
        Date now = new Date();
        String line = new SimpleDateFormat("h:mm:ss a", Locale.US).format(now) + "  " + text;
        lines.add(line);
        while (lines.size() > KEEP) lines.remove(0);
        RobotLog.ii(ThreeWheelTuner.DIAGNOSTIC_TAG, "LOG %s", text);
        try {
            File dir = new File(AppUtil.FIRST_FOLDER, "team3861");
            if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("cannot create " + dir);
            try (FileWriter out = new FileWriter(new File(dir, "autotune-log.txt"), true)) {
                out.write(new SimpleDateFormat("yyyy-MM-dd ", Locale.US).format(now) + line + "\n");
            }
        } catch (IOException e) {
            RobotLog.ww(ThreeWheelTuner.DIAGNOSTIC_TAG, "Tuner log file not written: %s", e.getMessage());
        }
    }

    static synchronized List<String> recent() {
        return new ArrayList<>(lines);
    }
}
