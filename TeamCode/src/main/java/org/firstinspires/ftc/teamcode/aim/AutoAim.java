package org.firstinspires.ftc.teamcode.aim;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import static org.firstinspires.ftc.teamcode.aim.AimConfig.*;

/**
 * Glue: localizer -> shoot-on-the-move solver -> turret + flywheel + hood, plus the
 * "is this shot going in right now?" check used to gate the feeder.
 *
 * Usage, once per loop:
 *     autoAim.update();
 *     if (driverWantsToShoot && autoAim.readyToFire()) openGate(); else closeGate();
 */
public class AutoAim {

    public final PinpointLocalizer loc;
    public final ShotSolver solver = new ShotSolver();
    public final Turret turret;
    public final Shooter shooter;

    private ShotSolver.Solution sol;
    private boolean enabled = true;
    private double lateralMissIn, rangeMissIn, allowedRange, allowedLateral;
    private boolean inZone = false;
    /** Where the aim comes from: 0 = here (in zone), 1 = zone ahead, -1 = zone behind, 2 = no zone found. */
    private int aimSource = 0;
    private double zoneOffsetIn = 0;   // distance to the zone-entry point (+ ahead, - behind)

    public AutoAim(HardwareMap hw) {
        loc = new PinpointLocalizer(hw);
        turret = new Turret(hw);
        shooter = new Shooter(hw);
    }

    public void setGoal(double x, double y, double z) {
        solver.setGoal(x, y, z);
    }

    /** Turn auto-aim off (turret holds its last target, flywheel stops) e.g. while intaking. */
    public void setEnabled(boolean on) {
        enabled = on;
    }

    public void update() {
        loc.update();

        // Solve with the flywheel's MEASURED speed: time of flight, hood angle and the predicted
        // miss all use the speed the ball would actually leave with if fired now.
        double measured = shooter.rpm();
        boolean spinning = measured > 0.3 * Math.max(shooter.targetRpm(), 1);
        double rpmForSolve = spinning ? measured : -1;
        sol = solver.solve(loc, rpmForSolve);

        // --- scoring zone: could a ball fired from here at the TARGET speed go in?
        inZone = notPastGoal(loc.y) && canScore(solver.solve(loc, -1));
        int newSource = 0;
        zoneOffsetIn = 0;
        if (!inZone) {
            // Not in range: aim, hood and flywheel are set from the first in-zone point along the
            // direction of travel (or behind, if there is none ahead), so the robot is already
            // lined up and spun up when it gets there.
            double t = AIM_LOOKAHEAD_S;
            double bx = loc.x + loc.vx * t, by = loc.y + loc.vy * t;
            double h = loc.headingRad + loc.omega * t;
            double ux, uy;
            if (loc.speed() > ZONE_MIN_SPEED_IN_S) {          // along the robot's velocity
                ux = loc.vx / loc.speed();
                uy = loc.vy / loc.speed();
            } else {                                          // standing still: along the goal line
                double dx = solver.goalX() - bx, dy = solver.goalY() - by;
                double n = Math.max(Math.hypot(dx, dy), 1e-6);
                ux = dx / n;
                uy = dy / n;
            }
            double s = findZoneEntry(bx, by, h, ux, uy, +1);
            if (Double.isNaN(s)) s = findZoneEntry(bx, by, h, ux, uy, -1);
            if (!Double.isNaN(s)) {
                sol = solver.solveFrom(bx + ux * s, by + uy * s, h, loc.vx, loc.vy, loc.omega,
                                       rpmForSolve);
                newSource = s > 0 ? 1 : -1;
                zoneOffsetIn = s;
            } else {
                newSource = 2;                                // no zone on this line: aim from here
            }
        }
        if (newSource != aimSource) turret.resetAimRate();  // the aim point jumped
        aimSource = newSource;

        // Turret angle correction: saved table for this distance + the live dpad trim (+ = left).
        sol.turretTargetDeg = ShotSolver.wrapDeg(sol.turretTargetDeg + turretOffsetDeg());

        // The flywheel SETPOINT comes from a plan at the target speed, so it doesn't chase itself.
        ShotModel.Plan nominal = ShotModel.plan(sol.distance, solver.goalZ(), -1);

        if (enabled) {
            turret.aim(sol, loc.omega);
            shooter.setTargetRpm(nominal.targetRpm);
            shooter.setHoodAngle(sol.plan.launchDeg);   // re-solved for the measured speed
        } else {
            turret.update();
            shooter.stop();
        }
        shooter.update();

        // --- predicted miss at the goal if a ball left right now
        double errRad = Math.toRadians(turret.errorDeg());
        lateralMissIn = sol.realDistance * Math.tan(errRad);
        rangeMissIn = sol.plan.rangeMissIn;
        allowedRange = ShotModel.allowedRangeMiss(sol.plan.entryDeg);
        allowedLateral = ShotModel.allowedLateralMiss();
    }

    /** True if a ball fired from this solution's position at the target speed would go in. */
    private static boolean canScore(ShotSolver.Solution s) {
        double allowed = ShotModel.allowedRangeMiss(s.plan.entryDeg);
        return s.converged
                && s.plan.feasible
                && allowed > 0
                && Math.abs(s.plan.rangeMissIn) <= allowed
                && Turret.canReach(s.turretTargetDeg);
    }

    /**
     * Distance (in) along (ux, uy) from (bx, by) to the first point in the scoring zone, searching
     * forward (dir = +1) or backward (dir = -1). Returned signed: negative = behind. NaN if none
     * within ZONE_SEARCH_MAX_IN.
     */
    private double findZoneEntry(double bx, double by, double h, double ux, double uy, int dir) {
        double prev = 0;
        for (double d = ZONE_SEARCH_STEP_IN; d <= ZONE_SEARCH_MAX_IN; d += ZONE_SEARCH_STEP_IN) {
            if (zoneAt(bx, by, h, ux, uy, dir * d)) {
                double lo = prev, hi = d;                 // lo out of zone, hi in: bisect the edge
                for (int i = 0; i < 4; i++) {
                    double mid = 0.5 * (lo + hi);
                    if (zoneAt(bx, by, h, ux, uy, dir * mid)) hi = mid; else lo = mid;
                }
                return dir * hi;
            }
            prev = d;
        }
        return Double.NaN;
    }

    private boolean zoneAt(double bx, double by, double h, double ux, double uy, double s) {
        double py = by + uy * s;
        return notPastGoal(py)
                && canScore(solver.solveFrom(bx + ux * s, py, h, loc.vx, loc.vy, loc.omega, -1));
    }

    /** The zone ends at the goal: a robot whose y is beyond the goal's y is out (AimConfig). */
    private boolean notPastGoal(double robotY) {
        return robotY <= solver.goalY() + ZONE_PAST_GOAL_Y_MARGIN_IN;
    }

    // ------------------------------------------------------------------ manual trims / calibration
    /** Live turret trim from the dpad, deg (+ = left). Not saved until saveCalibrationPoint(). */
    public double turretTrimDeg = 0;

    /** Total turret offset at the current distance: saved table + live trim. */
    public double turretOffsetDeg() {
        double d = sol == null ? 0 : sol.distance;
        return AimCalibration.interpOrZero(TURRET_TRIM_TABLE, d) + turretTrimDeg;
    }

    /** Distance the calibration tables are indexed by (horizontal, turret to the aim point). */
    public double calibrationDistance() {
        return sol == null ? Double.NaN : sol.distance;
    }

    /**
     * Fold the live trims into the tables at the current distance, save them to the file, and
     * zero the trims (the tables now hold them, so the aim doesn't change). Returns a message.
     */
    public String saveCalibrationPoint() {
        if (sol == null) return "nothing to save yet";
        if (loc.speed() > 2.0) return "NOT SAVED: stop the robot first";
        double d = sol.distance;
        double speed = ShotModel.speedBias(d);              // table x trim at this distance
        double turretDeg = turretOffsetDeg();
        SPEED_BIAS_TABLE = AimCalibration.merge(SPEED_BIAS_TABLE, d, speed);
        TURRET_TRIM_TABLE = AimCalibration.merge(TURRET_TRIM_TABLE, d, turretDeg);
        ShotModel.speedTrim = 1.0;
        turretTrimDeg = 0;
        return String.format(java.util.Locale.US, "point at %.0f in: speed x%.3f, turret %+.1f°. %s",
                d, speed, turretDeg, AimCalibration.save());
    }

    /** Remove the saved point nearest the current distance and save. Returns a message. */
    public String deleteCalibrationPoint() {
        if (sol == null) return "nothing to delete";
        double d = sol.distance;
        double[][] s = AimCalibration.removeNear(SPEED_BIAS_TABLE, d);
        if (s.length > 0) SPEED_BIAS_TABLE = s;              // never leave the speed table empty
        TURRET_TRIM_TABLE = AimCalibration.removeNear(TURRET_TRIM_TABLE, d);
        return String.format(java.util.Locale.US, "removed points near %.0f in. %s", d, AimCalibration.save());
    }

    /** True when the robot is somewhere a shot can go in (see AimConfig "scoring zone"). */
    public boolean inZone() {
        return inZone;
    }

    /** True when a ball released now is predicted to go in. */
    public boolean readyToFire() {
        return enabled
                && inZone
                && sol != null
                && sol.converged
                && sol.plan.feasible
                && !turret.atLimit()
                && Math.abs(rangeMissIn) <= allowedRange
                && Math.abs(lateralMissIn) <= allowedLateral;
    }

    public ShotSolver.Solution solution() {
        return sol;
    }

    public void stop() {
        turret.stop();
        shooter.stop();
    }

    public void addTelemetry(Telemetry t) {
        if (sol == null) return;
        t.addData("pose", "x %.1f  y %.1f  h %.1f°", loc.x, loc.y, Math.toDegrees(loc.headingRad));
        t.addData("robot vel", "%.1f in/s  turn %.0f °/s", loc.speed(), Math.toDegrees(loc.omega));
        t.addData("v along / across goal line", "%.1f / %.1f in/s", sol.vParallel, sol.vPerp);
        t.addData("dist real / virtual", "%.1f / %.1f in", sol.realDistance, sol.distance);
        t.addData("turret tgt / now / err", "%.1f / %.1f / %.2f°",
                turret.targetDeg(), turret.angleDeg(), turret.errorDeg());
        t.addData("turret ff vel", "%.0f °/s%s", turret.targetVelDps(), turret.atLimit() ? "  AT LIMIT" : "");
        t.addData("flywheel tgt / now", "%.0f / %.0f rpm", shooter.targetRpm(), shooter.rpm());
        t.addData("exit speed / backspin", "%.0f in/s / %.0f rpm",
                sol.plan.exitSpeed, ShotModel.ballBackspinRpm(shooter.rpm()));
        t.addData("release height", "%.2f in", sol.plan.exitHeightIn);
        t.addData("launch / entry / tof", "%.1f° / %.1f° / %.2f s",
                sol.plan.launchDeg, sol.plan.entryDeg, sol.plan.timeOfFlight);
        t.addData("miss range / lateral", "%.1f (±%.1f) / %.1f (±%.1f) in",
                rangeMissIn, allowedRange, lateralMissIn, allowedLateral);
        String zone;
        switch (aimSource) {
            case 0:  zone = "IN ZONE"; break;
            case 1:  zone = String.format("OUT: aiming from %.0f in ahead", zoneOffsetIn); break;
            case -1: zone = String.format("OUT: aiming from %.0f in behind", -zoneOffsetIn); break;
            default: zone = "OUT: no zone along this line, aiming from here"; break;
        }
        t.addData("scoring zone", zone);
        t.addData("READY", readyToFire());
    }
}
