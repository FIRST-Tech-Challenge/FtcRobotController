package org.firstinspires.ftc.teamcode.methods;

import java.util.ArrayList;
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
    public static final List<Point> CLOSE = Collections.unmodifiableList(Arrays.asList(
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

    // Far side (Dec 11). Same copy rules as CLOSE. From shooting-red-scoring-1797041891041-441940987.csv
    // rows 1-8 (row 9, saved at (65.83, 117.39), deliberately left out) and
    // shooting-red-scoring-1797043099575-1393876960.csv rows 1-4.
    public static final List<Point> FAR = Collections.unmodifiableList(Arrays.asList(
            new Point(12, 66.04142316683071, 126.70706200787401, 272.84754434163517, -6.563814866760168, 1479),   // ...041 row 1
            new Point(13, 88.74247393270177, 127.06606406865158, 271.44940461853355, -33.32398316970547, 1479),   // ...041 row 2
            new Point(14, 110.40949303334153, 126.76785686823328, 270.1291973538618, -49.22861150070126, 1529),   // ...041 row 3
            new Point(15, 132.2063199741634, 126.58735620693898, 270.83095147975644, -57.81206171107994, 1632),   // ...041 row 4
            new Point(16, 38.89616478146531, 126.50025375246064, 272.36893249592487, 26.7601683029453, 1478),     // ...041 row 5
            new Point(17, 21.600488377368354, 124.51193021038387, 274.1573287376335, 44.93688639551192, 1503),   // ...041 row 6 (also RED2TIP_FAR)
            new Point(18, 21.918983759842522, 116.36368879183071, 276.0457462695478, 44.93688639551192, 1503),   // ...041 row 7
            new Point(19, 41.21685839074804, 117.5416961429626, 270.4936084366495, 35.34361851332398, 1475),     // ...041 row 8
            new Point(20, 64.54086664154774, 120.92897430179626, 269.5994547120248, -0.25245441795231416, 1527), // ...099 row 1
            new Point(21, 85.68947619340551, 120.7156492218258, 271.9448733711155, -37.11079943899018, 1483),    // ...099 row 2
            new Point(22, 111.24989426980808, 120.12763556532974, 271.6640706339579, -58.569424964936886, 1524), // ...099 row 3
            new Point(23, 133.01798182209646, 119.91768423966536, 272.35577072139426, -66.14305750350631, 1624)  // ...099 row 4
    ));

    /** Every teleop waypoint (CLOSE then FAR). nearest() searches this list. */
    public static final List<Point> ALL = Collections.unmodifiableList(concat(CLOSE, FAR));

    private static List<Point> concat(List<Point> a, List<Point> b) {
        List<Point> out = new ArrayList<>(a);
        out.addAll(b);
        return out;
    }

    /**
     * Red2Tip auto corner/far shooting spots. Corner is frozen at its previous waypoint value (old ID 2);
     * far is the Dec 11 far-side waypoint (see RED2TIP_FAR).
     * Red2Tip's close spot now uses CLOSE.get(0). Not in ALL: teleop nearest-point selection never picks them.
     * IDs 102/111 keep WaypointTurretCorrections keys separate from the new teleop IDs.
     * The corner speed/turret angle predates the two-wheel rebuild and chain change.
     */
    public static final Point RED2TIP_CORNER = new Point(102, 11.34150467519685, 13.251726045383244, 87.13372727966066, -36.40167364016737, 1467);
    // RED2TIP_FAR: shooting-red-scoring-1797041891041-441940987.csv row 6 (Dec 11, far side), the
    // recorded waypoint nearest the old far spot (27.56, 128.65; 1413 t/s, turret 28.62) at 7.3 in.
    // Same copy rules as ALL: A-snapshot X/Y, B heading, turret angle and target speed copied directly.
    public static final Point RED2TIP_FAR = new Point(111, 21.600488377368354, 124.51193021038387, 274.1573287376335, 44.93688639551192, 1503);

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
