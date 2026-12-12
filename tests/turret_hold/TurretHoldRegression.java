package org.firstinspires.ftc.teamcode.methods;

public final class TurretHoldRegression {
    private static void check(boolean value, String message) {
        if (!value) throw new AssertionError(message);
    }

    private static double output(TurretHoldControl.Settings s, double target, double angle, double speed) {
        return TurretHoldControl.power(s, target, angle, speed, s.toleranceDeg);
    }

    private static void controlChecks() {
        TurretHoldControl.Settings defaults = TurretHoldControl.DEFAULT;
        check(defaults.kp == .025 && defaults.kd == .0015 && defaults.minimumPower == .115 && defaults.toleranceDeg == .30,
                "Use the hardware-validated gains, minimum power and tolerance in production");
        check(output(defaults, 0, 1, 0) == -.115, "Minimum correction applies at a one-degree error");
        check(Math.abs(output(defaults, 0, 6, 0) + .15) < 1e-12, "Validated gain commands 2.5 percent per degree");
        check(Math.abs(output(defaults, 1, 0, 100) + .125) < 1e-12,
                "Validated damping brakes approach without imposing the drive minimum");
        check(output(defaults, 0, .30, 0) == 0, "Default 0.30-degree tolerance boundary (just over one encoder tick)");
        check(output(defaults, 0, .31, 0) < 0, "Correct outside the band");
        TurretHoldControl.Settings tuned = new TurretHoldControl.Settings(.05, .004, .12, .25);
        check(output(tuned, 0, 1, 0) == -.12, "Minimum drive overcomes static friction");
        check(output(tuned, 1, 0, 20) < 0, "Derivative feedback brakes approach velocity");
        check(Math.abs(output(tuned, 1, 0, 20)) < .12, "Do not impose the drive floor on braking");
        check(output(tuned, -179, 179, 0) == -.4, "Raw encoder error never wraps at the rear boundary");
        check(output(tuned, 180, 180, 20) == 0, "No outward power at the endpoint");
        check(output(tuned, 181, 0, 0) == 0, "Reject unreachable targets");
        check(output(tuned, 0, Double.NaN, 0) == 0, "Invalid feedback is fail-closed");
        check(output(tuned, 0, 1, Double.NaN) == 0, "Invalid velocity is fail-closed");
        try {
            new TurretHoldControl.Settings(Double.NaN, 0, 0, .25);
            throw new AssertionError("Reject invalid gains");
        } catch (IllegalArgumentException expected) { }
        ManualTurretPositionHold manual = new ManualTurretPositionHold();
        manual.reset(0);
        check(manual.update(1, 0, 0, true) == output(defaults, 0, 1, 0), "Calibration uses the same control law");
        // MainTeleOp owns waypoint selection/cancellation; both modes use this same hold lifecycle.
        manual.reset(60);
        check(manual.update(40, 0, 0, true) > .4 - 1e-9, "An active waypoint replaces the chassis-relative hold target");
        manual.reset(40);
        check(manual.update(40, 0, 0, true) == 0, "Cancelling navigation latches current position without returning to the waypoint");
        check(manual.update(41, 0, 0, true) == -.115, "Hold continues against disturbances during manual driving");
        check(manual.update(41, 0, -.25, true) == -.25, "Manual jog takes priority over the retained target");
        check(manual.update(35, 0, 0, true) == 0 && manual.targetDeg() == 35,
                "Release retains the manually chosen angle");
        check(manual.update(36, 0, 0, false) == 0, "BACK/reference/sensor guards suppress holding");
        check(manual.update(37, 0, 0, true) == 0 && manual.targetDeg() == 37,
                "Re-enable after a guard without chasing the previous hold target");
    }

    private static TurretHoldAutoTune simulatedRun(boolean frozen, boolean freezeValidation) {
        return simulatedRun(frozen, freezeValidation, 0);
    }

    private static TurretHoldAutoTune simulatedRun(boolean frozen, boolean freezeValidation, int guardTrip) {
        TurretHoldAutoTune tune = new TurretHoldAutoTune();
        double angle = 0, velocity = 0;
        boolean injected = false;
        for (int tick = 0; tick < 70000 && !tune.finished(); tick++) {
            boolean tripNow = guardTrip != 0 && !injected && tune.phaseName().equals("TRIAL")
                    && tune.stageName().equals("Velocity damping") && tune.settings().kd == 0;
            if (tripNow) {
                injected = true;
                angle = guardTrip == 1 ? 0 : 12;
                velocity = guardTrip == 1 ? 95 : 10;
            }
            double measured = Math.rint(angle * CoordinateTurretControl.TICKS_PER_DEGREE)
                    / CoordinateTurretControl.TICKS_PER_DEGREE;
            double power = tune.update(tick * .01, measured, velocity);
            if (tripNow) check(!tune.finished(), "Motion inside the travel boundary must not abort on assumed speed/prediction limits");
            check(Double.isFinite(power) && Math.abs(power) <= .4, "Every phase respects the power cap");
            check(Math.abs(tune.target()) <= 6, "Targets retain braking room inside the 15-degree bound");
            check(Math.abs(angle) < 15, "Simulated travel stays within the user limit");
            if (freezeValidation && tune.stageName().equals("Validation")) {
                velocity = 0;
            } else if (!frozen) {
                double desired = Math.signum(power) * Math.max(0, Math.abs(power) - .06) * 100;
                if (Math.abs(velocity) < .5 && Math.abs(power) < .10) desired = 0;
                velocity += (desired - velocity) * (power == 0 ? .3 : .15);
                angle += velocity * .01;
            }
        }
        check(tune.finished(), "The complete search terminates within its expected duration");
        if (guardTrip != 0) {
            check(injected, "Exercise motion that previously triggered the assumed speed/prediction limits");
        }
        check(tune.update(1000, 0, 0) == 0, "Completed/aborted runs remain stopped");
        return tune;
    }

    private static void faultChecks() {
        TurretHoldAutoTune aborted = new TurretHoldAutoTune();
        aborted.update(0, 0, 0);
        aborted.abort("Operator B");
        check(aborted.update(.01, 0, 0) == 0 && !aborted.recommended(), "Cancel never recommends partial data");
        check(aborted.report().contains("NO VALIDATED RECOMMENDATION"), "Abort report explicitly rejects recommendations");
        double[][] faults = {{.01, 15, 0}, {.01, -15, 0},
                {.2, 0, 0}, {0, 0, 0}, {.01, Double.NaN, 0}};
        for (double[] fault : faults) {
            TurretHoldAutoTune tune = new TurretHoldAutoTune();
            tune.update(0, 0, 0);
            check(tune.update(fault[0], fault[1], fault[2]) == 0 && tune.finished(),
                    "Travel, non-finite and timing faults brake immediately");
        }
        TurretHoldAutoTune wrongSign = new TurretHoldAutoTune();
        for (int i = 0; i <= 201; i++) wrongSign.update(i * .01, 0, 0);
        check(wrongSign.update(2.02, -.6, -1) == 0 && wrongSign.finished(), "Breakaway verifies encoder direction");
    }

    public static void main(String[] args) {
        controlChecks();
        faultChecks();
        TurretHoldAutoTune frozen = simulatedRun(true, false);
        check(!frozen.recommended() && frozen.status().contains("No breakaway"), "Frozen encoder cannot produce a recommendation");
        TurretHoldAutoTune completed = simulatedRun(false, false);
        check(completed.recommended(), "Quantized inertial plant produces a validated recommendation: " + completed.report());
        String report = completed.report();
        for (String stage : new String[]{"Baseline", "Proportional gain", "Velocity damping", "Minimum power", "Tolerance", "Validation"}) {
            check(report.contains(stage), "Exercise every search stage: " + stage);
        }
        check(report.contains("failed=0/14"), "Winner passes two full validation sequences, shoves included");
        check(report.contains("KP=0.2000") && report.contains("KP=0.1500"), "Search tests gains above the old KP 0.10 ceiling");
        check(report.contains("shove"), "Report describes the disturbance trials");
        check(report.contains("No defaults changed"), "Report identifies trial-only recommendations");
        check(simulatedRun(false, false, 1).recommended(), "Search continues after fast motion inside the travel boundary");
        check(simulatedRun(false, false, 2).recommended(), "Search continues after outward motion inside the travel boundary");
        TurretHoldAutoTune failedValidation = simulatedRun(false, true);
        check(!failedValidation.recommended() && failedValidation.status().contains("Validation failed"),
                "A successful search followed by poor validation must not recommend settings");
        System.out.println("Turret hold search, validation, quantized plant, control law, limits, faults and cancellation passed");
    }
}
