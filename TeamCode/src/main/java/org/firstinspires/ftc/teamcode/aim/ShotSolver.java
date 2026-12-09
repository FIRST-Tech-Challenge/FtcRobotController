package org.firstinspires.ftc.teamcode.aim;

import static org.firstinspires.ftc.teamcode.aim.AimConfig.*;

/**
 * Shoot-on-the-move solver ("virtual goal" method).
 *
 * Idea: once the ball leaves the shooter it keeps the shooter's own velocity, so in the air it
 * drifts by (shooter velocity x time of flight). Aim at a point that is shifted the OPPOSITE way
 * by that amount, and the drift carries the ball into the real goal.
 *
 *     virtualGoal = goal - shooterVelocity * timeOfFlight
 *
 * Time of flight depends on distance, and distance depends on the virtual goal, so we iterate
 * a few times (it converges in 2-4 steps at FTC speeds).
 *
 * This handles your parallel / perpendicular split automatically:
 *   - the component of velocity ALONG the robot-to-goal line changes the needed distance
 *     (driving toward the goal -> virtual goal is closer -> less rpm / flatter shot);
 *   - the component PERPENDICULAR to that line shifts the aim angle sideways (the "lead").
 * Both components are reported in the solution for telemetry.
 *
 * Robot rotation enters in two places:
 *   - the turret's target angle relative to the robot is (field aim angle - robot heading),
 *     and its feedforward speed is (rate of field aim angle - robot turn rate), so the turret
 *     spins opposite the robot as it turns;
 *   - the turret axis is not at the robot's center, so turning makes the turret axis itself
 *     move (velocity = omega x offset). That velocity is added to the shooter velocity.
 */
public class ShotSolver {

    public static class Solution {
        // where/when we expect to release
        public double shooterX, shooterY;       // turret axis at release, field frame
        public double shooterVx, shooterVy;     // its velocity at release
        public double headingAtReleaseRad;
        // virtual goal
        public double virtualGoalX, virtualGoalY;
        public double distance;                 // turret axis -> virtual goal, horizontal
        public double realDistance;             // turret axis -> real goal
        public double fieldAimRad;              // direction to shoot, field frame
        public double turretTargetDeg;          // relative to robot, wrapped to (-180, 180]
        public double vParallel, vPerp;         // shooter velocity along / across the goal line
        public boolean converged;
        public ShotModel.Plan plan;
    }

    private double goalX, goalY, goalZ;

    public void setGoal(double xIn, double yIn, double zIn) {
        goalX = xIn;
        goalY = yIn;
        goalZ = zIn;
    }

    public double goalZ() {
        return goalZ;
    }

    public double goalX() { return goalX; }
    public double goalY() { return goalY; }

    /**
     * @param loc          localizer, already updated this loop
     * @param measuredRpm  flywheel speed right now (or negative to plan with the target speed)
     */
    public Solution solve(PinpointLocalizer loc, double measuredRpm) {
        double t = AIM_LOOKAHEAD_S;

        // ---- 1. predict the robot's pose and velocity a little ahead (actuator lag)
        double aX = USE_ACCEL_PREDICTION ? loc.ax : 0;
        double aY = USE_ACCEL_PREDICTION ? loc.ay : 0;
        double aW = USE_ACCEL_PREDICTION ? loc.alpha : 0;

        double rx  = loc.x + loc.vx * t + 0.5 * aX * t * t;
        double ry  = loc.y + loc.vy * t + 0.5 * aY * t * t;
        double h   = loc.headingRad + loc.omega * t + 0.5 * aW * t * t;
        double rvx = loc.vx + aX * t;
        double rvy = loc.vy + aY * t;
        double w   = loc.omega + aW * t;
        return solveFrom(rx, ry, h, rvx, rvy, w, measuredRpm);
    }

    /**
     * Solve for a robot at a given pose and velocity (field frame): the real one (solve()), or a
     * hypothetical one, e.g. the point where the robot will enter the scoring zone.
     */
    public Solution solveFrom(double rx, double ry, double h, double rvx, double rvy, double w,
                              double measuredRpm) {
        Solution s = new Solution();
        s.headingAtReleaseRad = h;

        // ---- 2. turret axis position and velocity (robot velocity + omega x offset)
        double c = Math.cos(h), sn = Math.sin(h);
        double offX = TURRET_OFFSET_X_IN * c - TURRET_OFFSET_Y_IN * sn;   // offset in field frame
        double offY = TURRET_OFFSET_X_IN * sn + TURRET_OFFSET_Y_IN * c;
        s.shooterX  = rx + offX;
        s.shooterY  = ry + offY;
        s.shooterVx = rvx - w * offY;
        s.shooterVy = rvy + w * offX;

        double gvx = s.shooterVx * SOTM_GAIN, gvy = s.shooterVy * SOTM_GAIN;

        // ---- 3. iterate the virtual goal
        double vgx = goalX, vgy = goalY;
        ShotModel.Plan plan = null;
        double lastTof = -1;
        s.converged = false;
        for (int i = 0; i < SOTM_ITERATIONS; i++) {
            double d = Math.hypot(vgx - s.shooterX, vgy - s.shooterY);
            plan = ShotModel.plan(d, goalZ, measuredRpm);
            double tof = plan.timeOfFlight;
            vgx = goalX - gvx * tof;
            vgy = goalY - gvy * tof;
            if (lastTof >= 0 && Math.abs(tof - lastTof) < 0.003) {
                s.converged = true;
                break;
            }
            lastTof = tof;
        }
        // final plan against the final virtual goal
        s.distance = Math.hypot(vgx - s.shooterX, vgy - s.shooterY);
        s.plan = ShotModel.plan(s.distance, goalZ, measuredRpm);
        s.virtualGoalX = vgx;
        s.virtualGoalY = vgy;

        // ---- 4. directions
        double gdx = goalX - s.shooterX, gdy = goalY - s.shooterY;
        s.realDistance = Math.hypot(gdx, gdy);
        if (s.realDistance > 1e-6) {
            double ux = gdx / s.realDistance, uy = gdy / s.realDistance;
            s.vParallel = s.shooterVx * ux + s.shooterVy * uy;    // + = moving toward the goal
            s.vPerp     = -s.shooterVx * uy + s.shooterVy * ux;   // + = moving to the left of the line
        }
        s.fieldAimRad = Math.atan2(vgy - s.shooterY, vgx - s.shooterX);
        s.turretTargetDeg = wrapDeg(Math.toDegrees(s.fieldAimRad - h));
        return s;
    }

    public static double wrapDeg(double a) {
        a = a % 360.0;
        if (a > 180) a -= 360;
        if (a <= -180) a += 360;
        return a;
    }

    public static double wrapRad(double a) {
        return Math.toRadians(wrapDeg(Math.toDegrees(a)));
    }
}
