package org.firstinspires.ftc.teamcode.methods;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/** Approved RED_SCORING / tags 30-33 samples. No interpolation, mirroring or runtime CSV discovery. */
public final class ShootingWaypoints {
    public static final class Point {
        public final int id, velocityTicksPerSecond;
        public final double x, y, headingDeg, turretDeg;
        private Point(int id, double x, double y, double headingDeg, double turretDeg, int velocity) {
            this.id = id; this.x = x; this.y = y; this.headingDeg = headingDeg;
            this.turretDeg = turretDeg; velocityTicksPerSecond = velocity;
        }
    }

    // shooting-red-scoring-1797038616649-977459777.csv (Dec 11, tight chain, KS 0 / KV .005873325 /
    // KP .048 / KI .01, transfer 1300). Replaces all earlier entries. Same copy rules as before:
    // X/Y are the A snapshot; heading is turret_capture_heading_deg (B), matching turret_deg.
    // Already in the field frame: copy X/Y and B heading directly; no 180-degree transform.
    // Copy robot-relative turret angles and target speeds directly.
    // Ramp is independent; encoder zero ticks are deliberately not copied.
    public static final List<Point> ALL = Collections.unmodifiableList(Arrays.asList(
            new Point(1, 59.530058132381896, 15.19681915523499, 93.00562724874227, -3.281907433380084, 1464),
            new Point(2, 79.98968650036909, 14.565118504321482, 91.7200900242975, 24.488078541374474, 1472),
            new Point(3, 112.53512164739173, 14.120138573834277, 87.08486410633839, 53.77279102384291, 1579),
            new Point(4, 128.56220395546262, 14.20625701664001, 88.28879423057985, 58.8218793828892, 1681),
            new Point(5, 36.49427759365773, 17.463342861866387, 88.4540984688725, -33.32398316970547, 1471),
            new Point(6, 16.223354790154406, 20.0310474305641, 85.73382536775318, -46.95652173913043, 1523),
            new Point(7, 16.781885342335137, 27.62584536094365, 88.6774729754886, -58.064516129032256, 1518),
            new Point(8, 38.26938178595596, 25.86903970072589, 87.11010848551075, -36.100981767180926, 1487),
            new Point(9, 59.87871785802165, 19.545348159910187, 83.07895132793674, -2.2720897615708275, 1501),
            new Point(10, 83.69052196112206, 15.103298397514765, 81.10920673357509, 31.556802244039268, 1510),
            new Point(11, 107.9812742218258, 10.354490505428766, 80.21226629176903, 47.46143057503506, 1522)
    ));

    /**
     * Red2Tip auto shooting spots, frozen at their previous waypoint values (old IDs 1, 2 and 11) so the
     * auto is unchanged by the Dec 11 retune. Not in ALL: teleop nearest-point selection never picks them.
     * IDs 101/102/111 keep WaypointTurretCorrections keys separate from the new teleop IDs.
     * Speeds/turret angles predate the two-wheel rebuild and chain change; retune them for the auto.
     */
    public static final Point RED2TIP_CLOSE = new Point(101, 58.22274275652067, 11.869801198403668, 90.19369300896139, 3.7656903765690375, 1407);
    public static final Point RED2TIP_CORNER = new Point(102, 11.34150467519685, 13.251726045383244, 87.13372727966066, -36.40167364016737, 1467);
    public static final Point RED2TIP_FAR = new Point(111, 27.557010200079972, 128.65080585629923, 269.89468963889857, 28.619246861924687, 1413);

    private ShootingWaypoints() { }

    /** Nearest recorded X/Y; stable ties choose the first entry. Selection is never blended. */
    public static Point nearest(double x, double y) {
        if (!Double.isFinite(x) || !Double.isFinite(y)) return null;
        Point nearest = null;
        double best = Double.POSITIVE_INFINITY;
        for (Point point : ALL) {
            double distance = Math.hypot(point.x - x, point.y - y);
            if (distance < best) { best = distance; nearest = point; }
        }
        return nearest;
    }
}
