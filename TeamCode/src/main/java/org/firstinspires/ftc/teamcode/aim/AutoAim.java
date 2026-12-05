package org.firstinspires.ftc.teamcode.aim;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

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
        sol = solver.solve(loc, spinning ? measured : -1);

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

    /** True when a ball released now is predicted to go in. */
    public boolean readyToFire() {
        return enabled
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
        t.addData("READY", readyToFire());
    }
}
