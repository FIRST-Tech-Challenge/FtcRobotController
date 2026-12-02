package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.qualcomm.robotcore.util.RobotLog;

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.Locale;

import fi.iki.elonen.NanoHTTPD;

/**
 * Small side server for the tuner page (user, Nov 27 2026), on port 10159 of the Control Hub:
 *   GET  /live     the measurement in progress: pod counts, inches, x/y/heading, updated ~10 times a second.
 *                  Pedro's own page protocol has no way to send numbers while a measurement runs.
 *   POST /release  drop a stale tuner connection. The robot allows one AutoTune page at a time, and when a
 *                  laptop's network drops the robot may never hear the old page close, so every new page got
 *                  "A tuning client is already connected" until the app restarted. The page offers this as
 *                  a "Take over" button instead of "Something went wrong".
 */
public final class ThreeWheelLive {
    static final int PORT = 10159;
    private static Server server;

    private ThreeWheelLive() {}

    /** Safe to call any number of times. */
    public static synchronized void start() {
        if (server != null) return;
        try {
            server = new Server();
            server.start(NanoHTTPD.SOCKET_READ_TIMEOUT, true);
            RobotLog.ii(ThreeWheelTuner.DIAGNOSTIC_TAG, "Tuner live feed on port %d", PORT);
        } catch (java.net.BindException e) {
            server = null;   // another copy of this class already serves the port; the data is shared, so that's fine
        } catch (Exception e) {
            server = null;
            RobotLog.ww(ThreeWheelTuner.DIAGNOSTIC_TAG, "Tuner live feed not started: %s", e.toString());
        }
    }

    static void publish(String json) { System.setProperty("team3861.tw3.live", json); }


    /** Keeps the latest results for GET /results.txt and writes them to FIRST/team3861 on the Control Hub. */
    static void saveResults(String text) {
        System.setProperty("team3861.tw3.results", text);
        try {
            java.io.File dir = new java.io.File(org.firstinspires.ftc.robotcore.internal.system.AppUtil.FIRST_FOLDER, "team3861");
            if (!dir.isDirectory()) dir.mkdirs();
            String stamp = new java.text.SimpleDateFormat("yyyyMMdd-HHmm", Locale.US).format(new java.util.Date());
            for (String name : new String[]{"pedro-three-wheel-" + stamp + ".txt", "pedro-three-wheel-latest.txt"}) {
                try (java.io.FileWriter out = new java.io.FileWriter(new java.io.File(dir, name), false)) { out.write(text); }
            }
            ThreeWheelLog.add("Results saved: FIRST/team3861/pedro-three-wheel-%s.txt (also /results.txt on port %d)", stamp, PORT);
        } catch (java.io.IOException e) {
            RobotLog.ww(ThreeWheelTuner.DIAGNOSTIC_TAG, "results file not written: %s", e.getMessage());
        }
    }

    static void idle() { System.setProperty("team3861.tw3.live", "{\"active\":false}"); }

    /** Releases the AutoTune server's current page connection, if any. Returns what happened. */
    static synchronized String releaseStaleConnection() {
        try {
            Class<?> wsServer = Class.forName("com.pedropathing.tuning.autotune.WebSocketServer");
            Field active = wsServer.getDeclaredField("activeSocket");
            active.setAccessible(true);
            Object socket = active.get(null);
            if (socket == null) return "nothing to release";
            for (String name : new String[]{"abortSession", "release"}) {
                try {
                    Method m = socket.getClass().getDeclaredMethod(name);
                    m.setAccessible(true);
                    m.invoke(socket);
                } catch (Exception e) {
                    RobotLog.ww(ThreeWheelTuner.DIAGNOSTIC_TAG, "release: %s failed: %s", name, e.toString());
                }
            }
            if (active.get(null) == socket) active.set(null, null);   // make sure the slot is free
            try {
                Method close = socket.getClass().getMethod("close",
                        Class.forName("fi.iki.elonen.NanoWSD$WebSocketFrame$CloseCode"), String.class, boolean.class);
                Object goingAway = Enum.valueOf((Class) Class.forName("fi.iki.elonen.NanoWSD$WebSocketFrame$CloseCode"), "GoingAway");
                close.invoke(socket, goingAway, "Released for a new page", false);
            } catch (Exception ignored) {
                // A dead connection may not close cleanly; the slot is already free.
            }
            ThreeWheelLog.add("Released a stale tuner connection so a new page can connect");
            return "released";
        } catch (Exception e) {
            RobotLog.ww(ThreeWheelTuner.DIAGNOSTIC_TAG, "release failed: %s", e.toString());
            return "failed: " + e.getClass().getSimpleName();
        }
    }

    private static final class Server extends NanoHTTPD {
        Server() { super(PORT); }

        @Override
        public Response serve(IHTTPSession session) {
            Response r;
            String uri = session.getUri();
            if ("/live".equals(uri)) {
                r = newFixedLengthResponse(Response.Status.OK, "application/json", System.getProperty("team3861.tw3.live", "{\"active\":false}"));
            } else if ("/results.txt".equals(uri)) {
                r = newFixedLengthResponse(Response.Status.OK, "text/plain; charset=utf-8", System.getProperty("team3861.tw3.results", "No results yet. Finish the 3-step tuner first."));
                r.addHeader("Content-Disposition", "attachment; filename=\"pedro-three-wheel.txt\"");
            } else if ("/release".equals(uri) && session.getMethod() == Method.POST) {
                r = newFixedLengthResponse(Response.Status.OK, "application/json",
                        String.format(Locale.ROOT, "{\"result\":\"%s\"}", releaseStaleConnection()));
            } else {
                r = newFixedLengthResponse(Response.Status.NOT_FOUND, "text/plain", "Not found");
            }
            r.addHeader("Access-Control-Allow-Origin", "*");
            r.addHeader("Cache-Control", "no-store");
            return r;
        }
    }
}
