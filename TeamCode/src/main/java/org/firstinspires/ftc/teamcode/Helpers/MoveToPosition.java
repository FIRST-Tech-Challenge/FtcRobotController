package org.firstinspires.ftc.teamcode.Helpers;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Mechanism.Drivetrain;

import java.util.function.Supplier;

    /**
     * cm,cm,radians is what all of this is measured in
     * to check, go to the Odometry.java file.
     */

    public class MoveToPosition {
        public Drivetrain dt;
        private Pose target;
        private double[] errThreshold, maxVel;
        private final double[] pos = new double[3]; // cm, cm, radians

        PID xController = new PID(0.02, 1e-4, 0, () -> pos[0]);
        PID yController = new PID(0.02, 1e-4, 0, () -> pos[1]);
        PID headingController = new PID(1, 0, 0.3, () -> pos[2]);

        public static class Pose {
            public double x, y, heading; // cm, cm, radians
            public Pose(double x, double y, double heading) {
                this.x = x; this.y = y; this.heading = heading;
            }
        }

        double normalizeAngle(double r) {
            if (!Double.isFinite(r)) return 0;
            return Math.atan2(Math.sin(r), Math.cos(r));
        }

        public void start(Pose target, double[] errThreshold, double[] maxVel) {
            this.target = target;
            this.errThreshold = errThreshold;
            this.maxVel = maxVel;
            xController.reset(); yController.reset(); headingController.reset();
            xController.setTarget(target.x);
            yController.setTarget(target.y);
        }

        /** Call every loop(). Returns true when finished. */
        public boolean update() {
            double[] p = dt.getPosition();   // one odo update per cycle
            pos[0] = p[0]; pos[1] = p[1]; pos[2] = p[2];
            if (!Double.isFinite(p[0]) || !Double.isFinite(p[1]) || !Double.isFinite(p[2])) {
                dt.robotOrientedDrive(0, 0, 0);
                return false;
            }
            double dX = target.x - pos[0];
            double dY = target.y - pos[1];
            double dT = normalizeAngle(target.heading - pos[2]);

            if (Math.abs(dX) < errThreshold[0] && Math.abs(dY) < errThreshold[1]
                    && Math.abs(dT) < errThreshold[2]) {
                dt.robotOrientedDrive(0, 0, 0);
                return true;
            }

            headingController.setTarget(pos[2] + dT);
            double xOut = clamp(xController.autoControl(), maxVel[0]);
            double yOut = clamp(yController.autoControl(), maxVel[1]);
            double tOut = clamp(headingController.autoControl(), maxVel[2]);

            dt.fieldOrientedDrive(-yOut, -xOut, tOut); // original mapping; change after hand-push test
            return false;
        }

        private static double clamp(double v, double m) {
            return Math.max(-m, Math.min(m, v));
        }
    }
