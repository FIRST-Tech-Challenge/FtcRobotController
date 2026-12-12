package org.firstinspires.ftc.teamcode.methods;

public final class PoseShootingControlRegression {
    static void check(boolean ok, String m) { if (!ok) throw new AssertionError(m); }

    /** Tiny world: pose with optional push, turret that slews at 120 deg/s, volley that shoots 4 balls 0.3 s apart. */
    static class Sim {
        final PoseShootingControl c = new PoseShootingControl();
        final PoseShootingControl.Inputs in = new PoseShootingControl.Inputs();
        double t, turret, x = 36, y = 22, h = 90;
        boolean volley; double volleyStart; int shots; String outcome = "";
        int fires, cancels;
        Sim(ShootingModel m) { c.setModel(m); in.x = x; }
        void step(double dt) {
            t += dt;
            in.now = t; in.x = x; in.y = y; in.heading = h; in.turretDeg = turret;
            in.volleyActive = volley; in.volleyShots = shots; in.volleyOutcome = outcome;
            c.update(in);
            in.press = false;
            double target = c.turretTargetDeg();
            if (Double.isFinite(target)) turret += Math.max(-120 * dt, Math.min(120 * dt, target - turret));
            if (c.fireEdge()) { fires++; volley = true; volleyStart = t; shots = 0; outcome = "Running"; }
            if (c.cancelFeed()) { cancels++; if (volley) { volley = false; outcome = c.cancelReason(); } }
            if (volley) {
                shots = (int) Math.min(4, Math.floor((t - volleyStart - .4) / .3) + 1);
                if (shots < 0) shots = 0;
                if (t - volleyStart > .4 + 3 * .3 + .5) { volley = false; outcome = "COMPLETE: 4 contacts detected"; }
            }
        }
        void run(double seconds) { for (int i = 0; i < Math.round(seconds / .02); i++) step(.02); }
    }

    public static void main(String[] args) {
        ShootingModel m = ShootingModel.initialGeometry().withKnots(new double[]{27.5, 42.8, 56.1, 69.4, 84.7},
                new double[]{1550, 1490, 1520, 1600, 1790}, new double[5]);

        // Normal sequence: pre-aim and pre-spin immediately, lock after settling, fire once, finish.
        Sim s = new Sim(m);
        s.step(.02);
        s.in.press = true; s.step(.02);
        check(s.c.state() == PoseShootingControl.State.SETTLING && s.c.prepareWheel(), "Settling with pre-spin");
        check(Double.isFinite(s.c.flywheelTarget()) && Double.isFinite(s.c.turretTargetDeg()), "Provisional targets");
        double[] hold = s.c.holdPose();
        check(hold[0] == 36 && hold[1] == 22 && hold[2] == 90, "Holds the press pose");
        check(s.fires == 0, "No fire before settling");
        s.run(.10);
        check(s.c.state() == PoseShootingControl.State.SETTLING, "Needs the full settle window");
        s.run(.10);
        check(s.c.state() != PoseShootingControl.State.SETTLING, "Locked after window: " + s.c.state());
        ShootingModel.Solution expected = m.evaluate(36, 22, 90);
        check(Math.abs(s.c.locked().turretDeg - expected.turretDeg) < 1e-9 && s.c.locked().speed == expected.speed, "Locked solution");
        s.run(1.0);
        check(s.fires == 1, "Fired exactly once: " + s.fires);
        s.run(2.0);
        check(s.c.state() == PoseShootingControl.State.IDLE && s.c.result().startsWith("Done: COMPLETE"), "Completed: " + s.c.result());
        check(s.c.lastLatency() > .4 && s.c.lastLatency() < 2.5, "Latency measured to first shot: " + s.c.lastLatency());
        check(s.cancels == 0 && s.c.holdPose() == null, "No cancel, drivetrain released");

        // No model: refused, nothing owned.
        Sim n = new Sim(null);
        n.in.press = true; n.step(.02);
        check(!n.c.active() && n.c.result().contains("No validated model"), "No model refused");

        // Out of region at press: refused.
        Sim o = new Sim(m); o.x = 63; o.y = 45;
        o.in.press = true; o.step(.02);
        check(!o.c.active() && o.c.result().startsWith("Refused"), "Out-of-region refused: " + o.c.result());

        // Reference / turret validity refused at press and aborts mid-sequence.
        Sim r = new Sim(m); r.in.referenceConfirmed = false; r.in.press = true; r.step(.02);
        check(!r.c.active() && r.c.result().contains("reference"), "Reference required");
        Sim tv = new Sim(m); tv.in.press = true; tv.step(.02); tv.run(.3);
        tv.in.turretValid = false; tv.step(.02);
        check(!tv.c.active() && tv.cancels == 1 && tv.c.result().contains("turret zero"), "Turret validity re-checked");

        // Never settles (robot oscillating 1.5 in): settle timeout.
        Sim osc = new Sim(m); osc.in.press = true; osc.step(.02);
        for (int i = 0; i < 150 && osc.c.active(); i++) { osc.x = 36 + ((i / 5) % 2 == 0 ? 1.5 : 0); osc.step(.02); }
        check(!osc.c.active() && osc.c.result().contains("did not settle") && osc.fires == 0, "Settle timeout: " + osc.c.result());

        // Slow creep inside tolerance but over the speed limit does not settle.
        Sim creep = new Sim(m); creep.in.press = true; creep.step(.02);
        for (int i = 0; i < 20; i++) { creep.x += .03; creep.step(.02); }   // 1.5 in/s, 0.6 in total
        check(creep.c.state() == PoseShootingControl.State.SETTLING, "Creeping robot is not settled");

        // Push during settling beyond the abort distance cancels.
        Sim push = new Sim(m); push.in.press = true; push.step(.02); push.x += 5; push.step(.02);
        check(!push.c.active() && push.c.result().contains("pushed"), "Push cancels");

        // Drift after lock, during firing: feed cancelled immediately.
        Sim drift = new Sim(m); drift.in.press = true; drift.step(.02);
        while (drift.fires == 0 && drift.t < 3) drift.step(.02);
        drift.run(.2);
        check(drift.volley, "Volley running");
        drift.x += 1.7; drift.step(.02);
        check(!drift.c.active() && drift.cancels == 1 && !drift.volley && drift.c.result().contains("moved"), "Drift cancels feed: " + drift.c.result());

        // Heading drift after lock.
        Sim turn = new Sim(m); turn.in.press = true; turn.step(.02);
        while (turn.c.state() != PoseShootingControl.State.AIMING && turn.t < 3) turn.step(.02);
        turn.h += 2.5; turn.step(.02);
        check(!turn.c.active() && turn.c.result().contains("moved"), "Heading drift cancels");

        // Turret knocked off while firing: abort only after the dwell.
        Sim knock = new Sim(m); knock.in.press = true; knock.step(.02);
        while (knock.fires == 0 && knock.t < 3) knock.step(.02);
        knock.step(.02);
        knock.turret += 3; knock.in.turretDeg = knock.turret;
        // Hold the turret off target (simulate it stuck) for 0.1 s: still running.
        double stuck = knock.turret;
        for (int i = 0; i < 5; i++) { knock.turret = stuck; knock.step(.02); }
        check(knock.c.active(), "Brief turret error tolerated");
        for (int i = 0; i < 5; i++) { knock.turret = stuck; knock.step(.02); }
        check(!knock.c.active() && knock.c.result().contains("turret") && !knock.volley, "Sustained turret error aborts: " + knock.c.result());

        // Turret never reaches the target: aim timeout, no fire.
        Sim jam = new Sim(m);
        jam.in.press = true; jam.step(.02);
        for (int i = 0; i < 200 && jam.c.active(); i++) { jam.turret = 0; jam.step(.02); jam.turret = 0; }
        check(!jam.c.active() && jam.fires == 0 && jam.c.result().contains("Timeout: turret"), "Aim timeout: " + jam.c.result());

        // Cancel inputs and second press, in every state.
        for (String phase : new String[]{"SETTLING", "AIMING", "FIRING"}) {
            for (String how : new String[]{"sticks", "Y"}) {
                Sim c = new Sim(m); c.in.press = true; c.step(.02);
                while (!c.c.state().name().equals(phase) && c.t < 3) c.step(.02);
                check(c.c.state().name().equals(phase), "Reached " + phase);
                if (how.equals("Y")) c.in.press = true; else c.in.cancelInput = "sticks";
                c.step(.02);
                c.in.cancelInput = null;
                check(!c.c.active() && c.cancels == 1 && !c.volley && c.c.holdPose() == null && !c.c.prepareWheel(),
                        how + " cancels in " + phase + ": " + c.c.result());
                c.run(1);
                check(!c.c.active() && c.fires <= 1, "Stays idle after cancel");
            }
        }

        // Volley that never starts (e.g. NOT STARTED) is reported, not waited on forever.
        Sim ns = new Sim(m) {
            @Override void step(double dt) { super.step(dt); if (volley && shots == 0 && t - volleyStart < .01) { volley = false; outcome = "NOT STARTED"; } }
        };
        ns.in.press = true; ns.step(.02);
        ns.run(2);
        check(!ns.c.active() && ns.c.result().contains("did not start"), "Volley start timeout: " + ns.c.result());

        // Whole-sequence timeout while a (stuck) volley never ends.
        Sim forever = new Sim(m) {
            @Override void step(double dt) { super.step(dt); if (volley) { shots = 0; volleyStart = t; } }
        };
        forever.in.press = true; forever.step(.02);
        forever.run(19);
        check(!forever.c.active() && forever.c.result().contains("whole sequence") && forever.cancels == 1, "Sequence timeout: " + forever.c.result());

        // Calibration speed override: aims from geometry outside the region, shoots at the given speed.
        Sim cal = new Sim(ShootingModel.initialGeometry());
        cal.c.setCalibrationSpeed(1725);
        cal.x = 132; cal.y = 9;
        cal.in.press = true; cal.step(.02);
        while (cal.fires == 0 && cal.t < 3) cal.step(.02);
        check(cal.fires == 1 && cal.c.locked().speed == 1725, "Calibration override fires at its speed");
        Sim nocal = new Sim(ShootingModel.initialGeometry());
        nocal.in.press = true; nocal.step(.02);
        check(!nocal.c.active(), "Geometry-only model never fires without calibration override: " + nocal.c.result());

        // External abort (GP1 LB) releases everything; no fire afterwards.
        Sim ab = new Sim(m); ab.in.press = true; ab.step(.02); ab.run(.1);
        ab.c.abort("Cancelled by GP1 LB", ab.t);
        check(!ab.c.active() && ab.c.holdPose() == null && !ab.c.prepareWheel(), "Abort releases");
        ab.run(1);
        check(ab.fires == 0, "No fire after abort");

        // Events are produced for logging.
        check(!s.c.drainEvents().isEmpty() && s.c.drainEvents().isEmpty(), "Events drain");
        System.out.println("PoseShootingControl settle/lock/aim/fire, refusals, continuous checks, cancels, timeouts and calibration override passed");
    }
}
