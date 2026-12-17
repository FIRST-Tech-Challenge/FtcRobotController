package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.ArrayList;
import java.util.List;

/**
 * Shared odometry toolkit for OdomTeleOp and OdomTuner.
 * See OdomConfig for the field coordinate frame.
 */
public final class OdomLib {

    private OdomLib() { }

    // =========================================================
    // SMALL HELPERS
    // =========================================================

    public static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a <= -Math.PI) a += 2 * Math.PI;
        return a;
    }

    public static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private static double nz(double v, double fallback) {
        return Math.abs(v) < 1e-6 ? fallback : v;
    }

    /** Mecanum mix. Same signs as FlightPathTesting. Returns {FL, FR, BL, BR}. */
    public static double[] mix(double ax, double lat, double yaw, boolean normalize) {
        double fl = ax + lat + yaw;
        double fr = ax - lat - yaw;
        double bl = ax - lat + yaw;
        double br = ax + lat - yaw;
        if (normalize) {
            double m = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                    Math.max(Math.abs(bl), Math.abs(br))));
            fl /= m; fr /= m; bl /= m; br /= m;
        }
        return new double[]{fl, fr, bl, br};
    }

    /** Distance from the tracking point to the robot edge that points along world direction (dx, dy). */
    public static double extentToward(double dx, double dy, double h) {
        double dotF = dx * Math.cos(h) + dy * Math.sin(h);
        double dotL = dx * -Math.sin(h) + dy * Math.cos(h);
        if (Math.abs(dotF) >= Math.abs(dotL)) {
            return dotF >= 0 ? OdomConfig.ROBOT_FRONT_IN : OdomConfig.ROBOT_BACK_IN;
        }
        return dotL >= 0 ? OdomConfig.ROBOT_LEFT_IN : OdomConfig.ROBOT_RIGHT_IN;
    }

    public static double robotRadius() {
        return Math.hypot(Math.max(OdomConfig.ROBOT_FRONT_IN, OdomConfig.ROBOT_BACK_IN),
                Math.max(OdomConfig.ROBOT_LEFT_IN, OdomConfig.ROBOT_RIGHT_IN));
    }

    /** Rising-edge detector (does not rely on the SDK's *WasPressed buffers). */
    public static final class Btn {
        private boolean prev;

        public boolean hit(boolean cur) {
            boolean r = cur && !prev;
            prev = cur;
            return r;
        }

        public void prime(boolean cur) {
            prev = cur;
        }
    }

    public static final class Pose {
        public double x, y, h;

        public Pose(double x, double y, double h) {
            this.x = x;
            this.y = y;
            this.h = h;
        }
    }

    // =========================================================
    // FIELD GEOMETRY  (from the BIOBUZZ ARENA spec, section 9)
    // =========================================================

    public static final class Field {
        public static final double HALF = 72.0;
        // Hive frame: 49.46 in. wide (X), hive length 42.91 in. (Y)
        public static final double HIVE_HALF_X = 24.75;
        public static final double HIVE_HALF_Y = 21.5;
        // HIVE centre-to-centre is 25.5 in.; cells are 12.04 in. long with 18.84 in. between them
        public static final double HIVE_CENTER_X = 12.75;
        public static final double CELL_CENTER_Y = 15.44;

        public static final String[] CLUSTER_NAMES = {"Red Scoring", "Red Audience", "Blue Scoring", "Blue Audience"};

        /** cluster index matches limelight.py: 0 red scoring, 1 red audience, 2 blue scoring, 3 blue audience. */
        public static double[] cellCenter(int cluster) {
            double x = cluster <= 1 ? -HIVE_CENTER_X : HIVE_CENTER_X;
            double y = (cluster % 2 == 0) ? CELL_CENTER_Y : -CELL_CENTER_Y;
            return new double[]{x, y};
        }

        public static double[] flowerPos(int i, double along) {
            switch (i) {
                case 0: return new double[]{-along, HALF};
                case 1: return new double[]{HALF, along};
                case 2: return new double[]{-HALF, -along};
                default: return new double[]{along, -HALF};
            }
        }

        /** Unit vector pointing from the wall into the field. */
        public static double[] flowerNormal(int i) {
            switch (i) {
                case 0: return new double[]{0, -1};
                case 1: return new double[]{-1, 0};
                case 2: return new double[]{1, 0};
                default: return new double[]{0, 1};
            }
        }
    }

    // =========================================================
    // TARGET POSES
    // =========================================================

    public static final class Targets {

        public static Pose shoot(int cluster) {
            double sx, sy;
            switch (cluster) {
                case 0: sx = OdomConfig.SHOOT_RED_SCORING_X; sy = OdomConfig.SHOOT_RED_SCORING_Y; break;
                case 1: sx = OdomConfig.SHOOT_RED_AUDIENCE_X; sy = OdomConfig.SHOOT_RED_AUDIENCE_Y; break;
                case 2: sx = OdomConfig.SHOOT_BLUE_SCORING_X; sy = OdomConfig.SHOOT_BLUE_SCORING_Y; break;
                default: sx = OdomConfig.SHOOT_BLUE_AUDIENCE_X; sy = OdomConfig.SHOOT_BLUE_AUDIENCE_Y; break;
            }
            double[] cell = Field.cellCenter(cluster);
            double h = Math.atan2(cell[1] - sy, cell[0] - sx) + Math.toRadians(OdomConfig.SHOOT_HEADING_OFFSET_DEG);
            return new Pose(sx, sy, wrap(h));
        }

        /** Robot pose with the flower mechanism facing flower i, {@code dist} inches from the wall. */
        public static Pose flower(int i, double dist) {
            double[] fp = Field.flowerPos(i, OdomConfig.FLOWER_ALONG_IN);
            double[] n = Field.flowerNormal(i);
            double tx = -n[1], ty = n[0]; // along-wall direction
            double facing = Math.atan2(-n[1], -n[0]); // direction pointing at the wall
            double h = wrap(facing - Math.toRadians(OdomConfig.FLOWER_SIDE_OFFSET_DEG));
            return new Pose(
                    fp[0] + n[0] * dist + tx * OdomConfig.FLOWER_TANGENT_OFFSET_IN,
                    fp[1] + n[1] * dist + ty * OdomConfig.FLOWER_TANGENT_OFFSET_IN,
                    h);
        }

        /** Nearest enabled flower, preferring the half of the field (far / audience) the robot is in. */
        public static int chooseFlower(double x, double y, boolean farHalf) {
            for (int pass = 0; pass < 2; pass++) {
                int best = -1;
                double bestD = 1e9;
                for (int i = 0; i < 4; i++) {
                    if (!OdomConfig.flowerEnabled(i)) continue;
                    double[] fp = Field.flowerPos(i, OdomConfig.FLOWER_ALONG_IN);
                    if (pass == 0 && (fp[1] > 0) != farHalf) continue;
                    double d = Math.hypot(fp[0] - x, fp[1] - y);
                    if (d < bestD) {
                        bestD = d;
                        best = i;
                    }
                }
                if (best >= 0) return best;
            }
            return -1;
        }

        /** Nearest flower of all four (used by the tuner). */
        public static int nearestFlower(double x, double y) {
            int best = 0;
            double bestD = 1e9;
            for (int i = 0; i < 4; i++) {
                double[] fp = Field.flowerPos(i, OdomConfig.FLOWER_ALONG_IN);
                double d = Math.hypot(fp[0] - x, fp[1] - y);
                if (d < bestD) {
                    bestD = d;
                    best = i;
                }
            }
            return best;
        }
    }

    // =========================================================
    // PATH PLANNER  (go around the hive structure)
    // =========================================================

    public static final class Planner {

        /** true if the segment passes through the INTERIOR of the box |x|<hx, |y|<hy. */
        static boolean hitsBox(double x0, double y0, double x1, double y1, double hx, double hy) {
            double dx = x1 - x0, dy = y1 - y0;
            double t0 = 0, t1 = 1;
            double[] p = {-dx, dx, -dy, dy};
            double[] q = {x0 + hx, hx - x0, y0 + hy, hy - y0};
            for (int i = 0; i < 4; i++) {
                if (Math.abs(p[i]) < 1e-12) {
                    if (q[i] <= 1e-9) return false;
                } else {
                    double r = q[i] / p[i];
                    if (p[i] < 0) {
                        if (r > t1) return false;
                        if (r > t0) t0 = r;
                    } else {
                        if (r < t0) return false;
                        if (r < t1) t1 = r;
                    }
                }
            }
            return t1 - t0 > 1e-9;
        }

        private static boolean inside(double x, double y, double hx, double hy) {
            return Math.abs(x) < hx && Math.abs(y) < hy;
        }

        private static double[] exitPoint(double x, double y, double hx, double hy) {
            double px = hx - Math.abs(x), py = hy - Math.abs(y);
            if (px < py) return new double[]{(x >= 0 ? 1 : -1) * (hx + 1.0), y};
            return new double[]{x, (y >= 0 ? 1 : -1) * (hy + 1.0)};
        }

        /**
         * Shortest path from (sx,sy) to (gx,gy) that stays outside the box |x|<hx, |y|<hy
         * (visibility graph over the four box corners). Returns waypoints AFTER the start, ending with the goal.
         */
        public static List<double[]> plan(double sx, double sy, double gx, double gy, double hx, double hy) {
            List<double[]> out = new ArrayList<>();
            double cx = sx, cy = sy;
            if (inside(sx, sy, hx, hy)) {
                double[] e = exitPoint(sx, sy, hx, hy);
                out.add(e);
                cx = e[0];
                cy = e[1];
            }
            double tx = gx, ty = gy;
            double[] goalExit = null;
            if (inside(gx, gy, hx, hy)) {
                goalExit = exitPoint(gx, gy, hx, hy);
                tx = goalExit[0];
                ty = goalExit[1];
            }

            double ex = hx + 1.0, ey = hy + 1.0;
            double[][] n = {{cx, cy}, {-ex, -ey}, {ex, -ey}, {ex, ey}, {-ex, ey}, {tx, ty}};
            int N = n.length;
            double[] dist = new double[N];
            int[] prev = new int[N];
            boolean[] done = new boolean[N];
            for (int i = 0; i < N; i++) {
                dist[i] = 1e18;
                prev[i] = -1;
            }
            dist[0] = 0;
            for (int iter = 0; iter < N; iter++) {
                int u = -1;
                for (int i = 0; i < N; i++) {
                    if (!done[i] && (u < 0 || dist[i] < dist[u])) u = i;
                }
                if (u < 0 || dist[u] >= 1e17) break;
                done[u] = true;
                for (int v = 0; v < N; v++) {
                    if (done[v]) continue;
                    if (hitsBox(n[u][0], n[u][1], n[v][0], n[v][1], hx, hy)) continue;
                    double d = dist[u] + Math.hypot(n[u][0] - n[v][0], n[u][1] - n[v][1]);
                    if (d < dist[v]) {
                        dist[v] = d;
                        prev[v] = u;
                    }
                }
            }

            List<double[]> mid = new ArrayList<>();
            if (prev[N - 1] >= 0) {
                for (int v = prev[N - 1]; v > 0; v = prev[v]) {
                    mid.add(0, n[v]);
                }
            }
            out.addAll(mid);
            if (goalExit != null) out.add(goalExit);
            out.add(new double[]{gx, gy});
            return out;
        }
    }

    // =========================================================
    // TRACKER  (Pinpoint wrapper: field pose, robot-frame speed, health)
    // =========================================================

    public static final class Tracker {
        private final GoBildaPinpointDriver pp;

        public double x, y, h;          // field pose (in, rad)
        public double vx, vy, w;        // raw field-frame velocity (in/s, rad/s)
        public double fwdVel, leftVel;  // filtered ROBOT-frame velocity (in/s): forward +, left +
        public double omega;            // filtered rad/s, CCW +
        public boolean referenced;      // pose is known to be in the field frame
        public boolean fault;
        public String faultText = "NOT READY";
        public String refText = "NEEDS CORNER RESET";
        public double freqHz;

        private double clock, jumpUntil;
        private boolean havePrev;
        private double px, py;

        public Tracker(GoBildaPinpointDriver pp) {
            this.pp = pp;
            this.referenced = OdomConfig.ASSUME_REFERENCED_AT_START;
        }

        public void configure() {
            pp.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            pp.setEncoderDirections(
                    OdomConfig.X_POD_REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                            : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    OdomConfig.Y_POD_REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                            : GoBildaPinpointDriver.EncoderDirection.FORWARD);
            if (OdomConfig.APPLY_POD_OFFSETS) {
                pp.setOffsets(OdomConfig.POD_X_OFFSET_MM, OdomConfig.POD_Y_OFFSET_MM, DistanceUnit.MM);
            }
            pp.update();
        }

        public boolean ok() {
            return referenced && !fault;
        }

        public Pose pose() {
            return new Pose(x, y, h);
        }

        public double speed() {
            return Math.hypot(vx, vy);
        }

        public void update(double dt) {
            clock += dt;
            pp.update();

            double nx = pp.getPosX(DistanceUnit.INCH);
            double ny = pp.getPosY(DistanceUnit.INCH);
            double nh = wrap(pp.getHeading(AngleUnit.RADIANS));
            double nvx = pp.getVelX(DistanceUnit.INCH);
            double nvy = pp.getVelY(DistanceUnit.INCH);
            double nw = pp.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
            freqHz = pp.getFrequency();

            boolean nan = Double.isNaN(nx) || Double.isNaN(ny) || Double.isNaN(nh)
                    || Double.isNaN(nvx) || Double.isNaN(nvy) || Double.isNaN(nw);

            if (!nan) {
                if (havePrev && dt > 1e-4) {
                    double d = Math.hypot(nx - px, ny - py);
                    if (d > 6.0 && d / dt > OdomConfig.MAX_PLAUSIBLE_SPEED_INPS) {
                        jumpUntil = clock + 0.5;
                        referenced = false;
                        refText = "POSE JUMP";
                    }
                }
                x = nx;
                y = ny;
                h = nh;
                vx = nvx;
                vy = nvy;
                w = nw;
                px = nx;
                py = ny;
                havePrev = true;
            }

            GoBildaPinpointDriver.DeviceStatus st = pp.getDeviceStatus();
            if (st != GoBildaPinpointDriver.DeviceStatus.READY) {
                fault = true;
                faultText = String.valueOf(st);
            } else if (nan) {
                fault = true;
                faultText = "NaN POSE";
            } else if (clock < jumpUntil) {
                fault = true;
                faultText = "POSE JUMP";
            } else {
                fault = false;
                faultText = "OK";
            }

            double tol = Field.HALF + OdomConfig.OUT_OF_FIELD_TOL_IN;
            if (referenced && (Math.abs(x) > tol || Math.abs(y) > tol)) {
                referenced = false;
                refText = "OUT OF FIELD";
            }

            double c = Math.cos(h), s = Math.sin(h);
            double rf = vx * c + vy * s;
            double rl = -vx * s + vy * c;
            double a = OdomConfig.VEL_FILTER_ALPHA;
            fwdVel += a * (rf - fwdVel);
            leftVel += a * (rl - leftVel);
            omega += a * (w - omega);
        }

        public void setPose(double nx, double ny, double nh) {
            pp.setPosition(new Pose2D(DistanceUnit.INCH, nx, ny, AngleUnit.RADIANS, nh));
            x = nx;
            y = ny;
            h = wrap(nh);
            px = x;
            py = y;
            havePrev = false;
        }

        /** Robot is pushed flush into the corner (sx, sy = +/-1). Heading must be the true field heading. */
        public void resetToCorner(int sx, int sy, double heading) {
            double nx = sx * (Field.HALF - extentToward(sx, 0, heading));
            double ny = sy * (Field.HALF - extentToward(0, sy, heading));
            setPose(nx, ny, heading);
            referenced = true;
            refText = "";
        }
    }

    // =========================================================
    // DRIVE ASSIST  (compensation + drift watchdog)
    // =========================================================
    // Everything is done in "power units": measured speed / (speed per power), so a gain of 1.0 means
    // "undo the unwanted motion with exactly the power that would have made it".
    //   axial   + forward        lateral + right        yaw + clockwise  (same as the stick sense in the teleop)
    // =========================================================

    public static final class Assist {
        public boolean enabled = OdomConfig.ASSIST_DEFAULT_ON;
        public boolean fallback;            // latched: compensation could not stop a constant drift
        public String fallbackText = "";
        public boolean driftConfirmed;      // drifting for > DRIFT_CONFIRM_S
        public boolean compActive;
        public double driftTimer;
        public String driftAxis = "";
        public double measAx, measLat, measYaw;
        public double compAx, compLat, compYaw;
        public final double[] out = new double[3];

        public boolean active() {
            return enabled && !fallback;
        }

        public void clearFallback() {
            fallback = false;
            fallbackText = "";
            driftTimer = 0;
            driftConfirmed = false;
        }

        /** Use a command as-is (limelight aiming keeps its own tuned loop). */
        public void passthrough(double ax, double lat, double yaw, double dt) {
            compAx = compLat = compYaw = 0;
            compActive = false;
            driftTimer = Math.max(0, driftTimer - 2 * dt);
            driftConfirmed = driftTimer > OdomConfig.DRIFT_CONFIRM_S;
            out[0] = clamp(ax, -1, 1);
            out[1] = clamp(lat, -1, 1);
            out[2] = clamp(yaw, -1, 1);
        }

        private static double axisComp(double cmd, double meas, double speedAbs, double deadband, boolean gate) {
            if (Math.abs(cmd) < OdomConfig.CMD_DEADBAND) {
                if (gate || speedAbs < deadband) return 0;
                return clamp(-OdomConfig.COMP_KP_IDLE * meas, -OdomConfig.COMP_MAX_IDLE, OdomConfig.COMP_MAX_IDLE);
            }
            return clamp(OdomConfig.COMP_KP_DRIVE * (cmd - meas), -OdomConfig.COMP_MAX_DRIVE, OdomConfig.COMP_MAX_DRIVE);
        }

        public void apply(Tracker t, double cAx, double cLat, double cYaw, boolean watchDrift, double dt) {
            double spA = nz(OdomConfig.AXIAL_SPEED_PER_POWER, 50.0);
            double spL = nz(OdomConfig.LATERAL_SPEED_PER_POWER, 40.0);
            double spW = nz(OdomConfig.ANGULAR_SPEED_PER_POWER, 4.5);

            measAx = t.fwdVel / spA;
            measLat = -t.leftVel / spL;
            measYaw = -t.omega / spW;

            double rot = Math.abs(t.omega);
            boolean gate = rot > OdomConfig.COMP_ROTATION_GATE_RADPS;
            boolean idleAx = Math.abs(cAx) < OdomConfig.CMD_DEADBAND;
            boolean idleLat = Math.abs(cLat) < OdomConfig.CMD_DEADBAND;
            boolean idleYaw = Math.abs(cYaw) < OdomConfig.CMD_DEADBAND;

            if (active()) {
                compAx = axisComp(cAx, measAx, Math.abs(t.fwdVel), OdomConfig.VEL_DEADBAND_INPS, false);
                compLat = axisComp(cLat, measLat, Math.abs(t.leftVel), OdomConfig.VEL_DEADBAND_INPS, gate);
                compYaw = axisComp(cYaw, measYaw, rot, OdomConfig.ANG_DEADBAND_RADPS, false);
            } else {
                compAx = compLat = compYaw = 0;
            }
            compActive = Math.abs(compAx) > 0.01 || Math.abs(compLat) > 0.01 || Math.abs(compYaw) > 0.01;

            // Drift watchdog: motion on an axis the driver is NOT commanding.
            boolean unexpected = false;
            String axis = "";
            if (idleAx && Math.abs(t.fwdVel) > OdomConfig.DRIFT_SPEED_THRESH_INPS) {
                unexpected = true;
                axis = "FWD";
            } else if (idleLat && !gate && Math.abs(t.leftVel) > OdomConfig.DRIFT_SPEED_THRESH_INPS) {
                unexpected = true;
                axis = "STRAFE";
            } else if (idleYaw && rot > OdomConfig.DRIFT_ANG_THRESH_RADPS) {
                unexpected = true;
                axis = "YAW";
            }

            if (watchDrift && active()) {
                if (unexpected) {
                    driftTimer += dt;
                    driftAxis = axis;
                } else {
                    driftTimer = Math.max(0, driftTimer - 2 * dt);
                }
            } else {
                driftTimer = Math.max(0, driftTimer - 2 * dt);
            }
            driftConfirmed = driftTimer > OdomConfig.DRIFT_CONFIRM_S;

            if (active() && driftTimer > OdomConfig.DRIFT_FAIL_S) {
                fallback = true;
                fallbackText = "constant " + driftAxis + " drift, compensation can't stop it";
                driftTimer = 0;
                driftConfirmed = false;
                compAx = compLat = compYaw = 0;
                compActive = false;
            }

            out[0] = clamp(cAx + compAx, -1, 1);
            out[1] = clamp(cLat + compLat, -1, 1);
            out[2] = clamp(cYaw + compYaw, -1, 1);
        }
    }

    // =========================================================
    // FOLLOWER  (odometry go-to with path around the hive)
    // =========================================================
    // Output is in the same power units as the sticks. Desired speeds (in/s, rad/s) are divided by the
    // calibrated speed-per-power, then the Assist closes the loop around the result.
    // =========================================================

    public static final class Follower {
        public final List<double[]> wps = new ArrayList<>();
        public int idx;
        public double goalH;
        public double speedCap;           // 0 = NAV_MAX_SPEED_INPS
        public double cmdAx, cmdLat, cmdYaw;
        public double distToGoal, headErrDeg;
        public boolean done;

        public void clear() {
            wps.clear();
            idx = 0;
            done = false;
            cmdAx = cmdLat = cmdYaw = 0;
        }

        public void start(Pose from, double gx, double gy, double gh, boolean avoidHive, double cap) {
            clear();
            goalH = gh;
            speedCap = cap;
            if (avoidHive) {
                double r = robotRadius() + OdomConfig.PATH_CLEARANCE_IN;
                wps.addAll(Planner.plan(from.x, from.y, gx, gy, Field.HIVE_HALF_X + r, Field.HIVE_HALF_Y + r));
            } else {
                wps.add(new double[]{gx, gy});
            }
        }

        public boolean update(Tracker t) {
            if (wps.isEmpty()) {
                cmdAx = cmdLat = cmdYaw = 0;
                done = true;
                return true;
            }
            double[] wp;
            boolean last;
            double dx, dy, dist;
            while (true) {
                wp = wps.get(idx);
                last = idx == wps.size() - 1;
                dx = wp[0] - t.x;
                dy = wp[1] - t.y;
                dist = Math.hypot(dx, dy);
                if (!last && dist < OdomConfig.WAYPOINT_TOL_IN) idx++;
                else break;
            }
            double[] goal = wps.get(wps.size() - 1);
            distToGoal = Math.hypot(goal[0] - t.x, goal[1] - t.y);

            double cap = speedCap > 0 ? speedCap : OdomConfig.NAV_MAX_SPEED_INPS;
            double v;
            if (last) {
                if (dist < OdomConfig.POS_TOL_IN) {
                    v = 0;
                } else {
                    v = clamp(Math.sqrt(2.0 * OdomConfig.NAV_DECEL_INPS2 * dist),
                            Math.min(OdomConfig.NAV_MIN_SPEED_INPS, cap), cap);
                }
            } else {
                v = cap;
            }
            double ux = dist > 1e-6 ? dx / dist : 0;
            double uy = dist > 1e-6 ? dy / dist : 0;
            double vxF = ux * v, vyF = uy * v;

            double err = wrap(goalH - t.h);
            headErrDeg = Math.toDegrees(err);
            double wDes;
            if (Math.abs(err) < Math.toRadians(OdomConfig.HEADING_TOL_DEG)) {
                wDes = 0;
            } else {
                wDes = clamp(OdomConfig.NAV_HEADING_KP * err, -OdomConfig.NAV_MAX_ANG_RADPS, OdomConfig.NAV_MAX_ANG_RADPS);
                if (Math.abs(wDes) < OdomConfig.NAV_MIN_ANG_RADPS) wDes = Math.signum(err) * OdomConfig.NAV_MIN_ANG_RADPS;
            }

            double c = Math.cos(t.h), s = Math.sin(t.h);
            double vf = vxF * c + vyF * s;
            double vl = -vxF * s + vyF * c;

            double ax = vf / nz(OdomConfig.AXIAL_SPEED_PER_POWER, 50.0);
            double lat = -vl / nz(OdomConfig.LATERAL_SPEED_PER_POWER, 40.0);
            double yaw = -wDes / nz(OdomConfig.ANGULAR_SPEED_PER_POWER, 4.5);

            double m = Math.max(Math.abs(ax), Math.max(Math.abs(lat), Math.abs(yaw))) / OdomConfig.NAV_OUTPUT_MAX;
            if (m > 1.0) {
                ax /= m;
                lat /= m;
                yaw /= m;
            }
            cmdAx = ax;
            cmdLat = lat;
            cmdYaw = yaw;

            done = last && dist < OdomConfig.POS_TOL_IN
                    && Math.abs(err) < Math.toRadians(OdomConfig.HEADING_TOL_DEG);
            return done;
        }
    }

    // =========================================================
    // LIMELIGHT READ  (python output from limelight.py)
    // =========================================================

    public static final class LLData {
        public boolean valid;
        public int cluster = -1;
        public double tx, ty, rangeIn, tags, stalenessMs;
        public String note = "";
    }

    public static void readLL(Limelight3A ll, LLData out, double maxStaleMs) {
        out.valid = false;
        out.cluster = -1;
        out.tx = out.ty = out.rangeIn = out.tags = 0;
        out.note = "no result";
        LLResult r = ll.getLatestResult();
        if (r == null) return;
        out.stalenessMs = r.getStaleness();
        if (r.getStaleness() >= maxStaleMs) {
            out.note = "stale";
            return;
        }
        double[] py = r.getPythonOutput();
        if (py == null || py.length < 7) {
            out.note = "no python output";
            return;
        }
        if (py[0] < 0.5) {
            out.note = "no tags";
            return;
        }
        out.valid = true;
        out.cluster = (int) Math.round(py[3]);
        out.tx = py[1];
        out.ty = py[2];
        out.tags = py[4];
        out.rangeIn = py[5] * 39.37;
        out.note = "ok";
    }

    // =========================================================
    // LIMELIGHT TILT SERVO  (moves the camera so ty sits where we want it)
    // =========================================================

    public static final class LimelightTilt {
        private final Servo servo;
        public double pos = OdomConfig.LL_SERVO_HOME;
        public String mode = "HOME";

        public LimelightTilt(Servo servo) {
            this.servo = servo;
        }

        /** Direct control (tuner). Ignores MIN/MAX so you can find them. */
        public void hold(double p) {
            pos = clamp(p, 0, 1);
            servo.setPosition(pos);
            mode = "MANUAL";
        }

        public void update(boolean haveTarget, double ty, boolean allowSearch, double timeS) {
            double desired;
            if (!OdomConfig.LL_SERVO_TRACK) {
                desired = OdomConfig.LL_SERVO_HOME;
                mode = "HOME";
            } else if (haveTarget) {
                double err = OdomConfig.LL_TY_TARGET_DEG - ty; // how far ty must move
                desired = pos;
                if (Math.abs(err) > OdomConfig.LL_TY_DEADBAND_DEG) {
                    desired = pos + OdomConfig.LL_SERVO_GAIN * err / nz(OdomConfig.LL_TY_DEG_PER_SERVO_UNIT, -250.0);
                }
                mode = "TRACK";
            } else if (allowSearch && OdomConfig.LL_SEARCH_ENABLED) {
                double per = Math.max(0.5, OdomConfig.LL_SEARCH_PERIOD_S);
                double ph = (timeS % per) / per;
                double tri = ph < 0.5 ? ph * 2 : 2 - ph * 2;
                desired = OdomConfig.LL_SERVO_MIN + (OdomConfig.LL_SERVO_MAX - OdomConfig.LL_SERVO_MIN) * tri;
                mode = "SEARCH";
            } else {
                desired = OdomConfig.LL_SERVO_HOME;
                mode = "HOME";
            }
            double step = clamp(desired - pos, -OdomConfig.LL_SERVO_MAX_STEP, OdomConfig.LL_SERVO_MAX_STEP);
            pos = clamp(pos + step, OdomConfig.LL_SERVO_MIN, OdomConfig.LL_SERVO_MAX);
            servo.setPosition(pos);
        }
    }

    // =========================================================
    // FTC DASHBOARD FIELD OVERLAY
    // (x right, y up, audience at the bottom; same frame as the pose)
    // =========================================================


    public static final class Overlay {

        // Field colors
        private static final String FIELD_BG = "#151D2B";
        private static final String FIELD_BORDER = "#90A4AE";
        private static final String GRID = "#344455";
        private static final String GRID_MAJOR = "#526579";
        private static final String HIVE = "#263747";

        private static final String RED = "#EF5350";
        private static final String BLUE = "#42A5F5";
        private static final String FLOWER = "#FFCA64";
        private static final String APPROACH = "#80CBC4";
        private static final String PATH = "#69DB8B";
        private static final String MUTED = "#78909C";

        private static void rect(Canvas c,
                                 double x0, double y0,
                                 double x1, double y1) {
            c.strokePolygon(
                    new double[]{x0, x1, x1, x0},
                    new double[]{y0, y0, y1, y1}
            );
        }

        private static void filledRect(Canvas c,
                                       double x0, double y0,
                                       double x1, double y1,
                                       String color) {
            c.setFill(color);
            c.fillPolygon(
                    new double[]{x0, x1, x1, x0},
                    new double[]{y0, y0, y1, y1}
            );
        }

        private static void circle(Canvas c, double x, double y,
                                   double radius, String color) {
            c.setStroke(color);
            c.strokeCircle(x, y, radius);
        }

        private static void line(Canvas c,
                                 double x1, double y1,
                                 double x2, double y2,
                                 String color, int width) {
            c.setStroke(color);
            c.setStrokeWidth(width);
            c.strokeLine(x1, y1, x2, y2);
            c.setStrokeWidth(1);
        }

        private static void cross(Canvas c, double x, double y,
                                  double size, String color) {
            line(c, x - size, y, x + size, y, color, 1);
            line(c, x, y - size, x, y + size, color, 1);
        }

        /**
         * Custom field background, grid, structures, and alliance zones.
         */
        public static void field(Canvas c) {

            double half = Field.HALF;

            // Main field background
            filledRect(c, -half, -half, half, half, FIELD_BG);

            // Tile grid
            for (int k = -48; k <= 48; k += 24) {

                String color = (k == 0) ? GRID_MAJOR : GRID;

                line(c, k, -half, k, half, color, k == 0 ? 2 : 1);
                line(c, -half, k, half, k, color, k == 0 ? 2 : 1);
            }

            // Field boundary
            c.setStroke(FIELD_BORDER);
            c.setStrokeWidth(2);
            rect(c, -half, -half, half, half);
            c.setStrokeWidth(1);

            // Centre point
            circle(c, 0, 0, 2.0, GRID_MAJOR);

            // Hive structure
            filledRect(
                    c,
                    -Field.HIVE_HALF_X,
                    -Field.HIVE_HALF_Y,
                    Field.HIVE_HALF_X,
                    Field.HIVE_HALF_Y,
                    HIVE
            );

            c.setStroke("#607D8B");
            rect(
                    c,
                    -Field.HIVE_HALF_X,
                    -Field.HIVE_HALF_Y,
                    Field.HIVE_HALF_X,
                    Field.HIVE_HALF_Y
            );

            // Cell locations
            double hl = 6.02;
            double hw = 10.0;
            double cy = Field.CELL_CENTER_Y;
            double cx = Field.HIVE_CENTER_X;

            c.setStroke(RED);
            rect(c, -cx - hw, cy - hl, -cx + hw, cy + hl);
            rect(c, -cx - hw, -cy - hl, -cx + hw, -cy + hl);

            c.setStroke(BLUE);
            rect(c, cx - hw, cy - hl, cx + hw, cy + hl);
            rect(c, cx - hw, -cy - hl, cx + hw, -cy + hl);

            // Flowers
            for (int i = 0; i < 4; i++) {

                double[] fp = Field.flowerPos(
                        i,
                        OdomConfig.FLOWER_ALONG_IN
                );

                double[] normal = Field.flowerNormal(i);

                boolean enabled = OdomConfig.flowerEnabled(i);
                String color = enabled ? FLOWER : MUTED;

                c.setFill(color);
                c.fillCircle(
                        fp[0] + normal[0] * 2.0,
                        fp[1] + normal[1] * 2.0,
                        2.8
                );

                circle(c, fp[0], fp[1], 4.0, color);
            }

            // Red loading zone and garden
            c.setStroke(RED);
            rect(c, -72, 24, -61, 48);
            rect(c, -72, -72, -49, -70);

            // Blue loading zone and garden
            c.setStroke(BLUE);
            rect(c, 61, -48, 72, -24);
            rect(c, 49, 70, 72, 72);
        }

        /**
         * Shooting targets and flower navigation points.
         */
        public static void targets(Canvas c) {

            // Shooting locations
            for (int i = 0; i < 4; i++) {

                Pose s = Targets.shoot(i);
                String color = i <= 1 ? RED : BLUE;

                circle(c, s.x, s.y, 3.0, color);
                circle(c, s.x, s.y, 1.4, color);

                double hx = s.x + 7 * Math.cos(s.h);
                double hy = s.y + 7 * Math.sin(s.h);

                line(c, s.x, s.y, hx, hy, color, 1);
            }

            // Flower approach and docking positions
            for (int i = 0; i < 4; i++) {

                Pose a = Targets.flower(
                        i,
                        OdomConfig.FLOWER_APPROACH_DIST_IN
                );

                Pose d = Targets.flower(
                        i,
                        OdomConfig.FLOWER_DOCK_DIST_IN
                );

                boolean enabled = OdomConfig.flowerEnabled(i);
                String color = enabled ? FLOWER : MUTED;

                line(c, a.x, a.y, d.x, d.y, APPROACH, 1);

                circle(c, a.x, a.y, 2.0, APPROACH);
                cross(c, a.x, a.y, 1.0, APPROACH);

                circle(c, d.x, d.y, 2.5, color);
            }
        }

        /**
         * Draw the planned navigation path.
         */
        public static void path(Canvas c, Pose robot,
                                List<double[]> wps, int fromIdx) {

            if (wps == null || wps.isEmpty()) return;

            int start = Math.max(0, Math.min(fromIdx, wps.size() - 1));
            int count = wps.size() - start;

            double[] xs = new double[count + 1];
            double[] ys = new double[count + 1];

            xs[0] = robot.x;
            ys[0] = robot.y;

            for (int i = 0; i < count; i++) {
                double[] w = wps.get(start + i);
                xs[i + 1] = w[0];
                ys[i + 1] = w[1];
            }

            c.setStroke(PATH);
            c.setStrokeWidth(2);
            c.strokePolyline(xs, ys);
            c.setStrokeWidth(1);

            double[] goal = wps.get(wps.size() - 1);

            circle(c, goal[0], goal[1], 3.0, PATH);
            cross(c, goal[0], goal[1], 1.5, PATH);
        }

        /**
         * Draw robot outline and heading.
         */
        public static void robot(Canvas c, Pose p, String color) {

            double f = OdomConfig.ROBOT_FRONT_IN;
            double b = OdomConfig.ROBOT_BACK_IN;
            double l = OdomConfig.ROBOT_LEFT_IN;
            double r = OdomConfig.ROBOT_RIGHT_IN;

            double[][] local = {
                    {f, l},
                    {f, -r},
                    {-b, -r},
                    {-b, l}
            };

            double cos = Math.cos(p.h);
            double sin = Math.sin(p.h);

            double[] xs = new double[4];
            double[] ys = new double[4];

            for (int i = 0; i < 4; i++) {
                xs[i] = p.x + local[i][0] * cos - local[i][1] * sin;
                ys[i] = p.y + local[i][0] * sin + local[i][1] * cos;
            }

            c.setStroke(color);
            c.setStrokeWidth(2);
            c.strokePolygon(xs, ys);
            c.setStrokeWidth(1);

            double hx = p.x + (f + 4) * cos;
            double hy = p.y + (f + 4) * sin;

            line(c, p.x, p.y, hx, hy, color, 2);

            c.setFill(color);
            c.fillCircle(p.x, p.y, 1.5);
        }
    }
}