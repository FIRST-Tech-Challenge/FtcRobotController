package org.firstinspires.ftc.teamcode.methods;

public final class FlywheelAutoTuneRegression {
    private static void check(boolean ok, String message) {
        if (!ok) throw new AssertionError(message);
    }
    private static void near(double actual, double expected, double tolerance) {
        check(Double.isFinite(actual) && Math.abs(actual - expected) <= tolerance,
                "Expected " + expected + ", got " + actual);
    }

    private static FlywheelAutoTune simulate(boolean validationSpike, double battery) {
        return simulate(validationSpike, battery, 0);
    }

    private static FlywheelAutoTune simulate(boolean validationSpike, double battery, double extraFriction) {
        return simulate(validationSpike, battery, extraFriction, false);
    }

    private static FlywheelAutoTune simulate(boolean validationSpike, double battery, double extraFriction, boolean combined) {
        return simulate(validationSpike, battery, extraFriction, combined, false);
    }

    private static FlywheelAutoTune simulate(boolean validationSpike, double battery, double extraFriction,
                                            boolean combined, boolean positionFeedback) {
        return simulate(validationSpike, battery, extraFriction, combined, positionFeedback, 0);
    }

    /** curvature adds curvature*v^2 volts of speed-dependent drag, so volts-vs-speed is not a straight line. */
    private static FlywheelAutoTune simulate(boolean validationSpike, double battery, double extraFriction,
                                            boolean combined, boolean positionFeedback, double curvature) {
        return simulate(validationSpike, battery, extraFriction, combined, positionFeedback, curvature, 1.0);
    }

    /** baseFriction is the plant's true KS in volts. */
    private static FlywheelAutoTune simulate(boolean validationSpike, double battery, double extraFriction,
                                            boolean combined, boolean positionFeedback, double curvature,
                                            double baseFriction) {
        FlywheelAutoTune tune = new FlywheelAutoTune();
        if (positionFeedback) tune.startCombinedPosition(0);
        else if (combined) tune.startCombined(0); else tune.start(0);
        double velocity = 0, position = 0;
        FlywheelPositionVelocity estimate60 = new FlywheelPositionVelocity(.060);
        FlywheelPositionVelocity estimate100 = new FlywheelPositionVelocity(.100);
        estimate60.update(0, 0); estimate100.update(0, 0);
        boolean injected = false;
        int validationTicks = 0;
        for (int i = 1; i < (combined ? 55000 : 35000) && tune.active(); i++) {
            double dt = .02;
            double friction = baseFriction + (tune.stage() == FlywheelAutoTune.Stage.CHARACTERIZE ? 0 : extraFriction);
            double drive = tune.power() * battery - friction;
            double equilibrium = drive <= 0 ? 0 : curvature == 0 ? drive / .005
                    : (-.005 + Math.sqrt(.005 * .005 + 4 * curvature * drive)) / (2 * curvature);
            velocity += (equilibrium - velocity) * (1 - Math.exp(-dt / .25));
            double measured = velocity + 1.5 * Math.sin(i * .61);
            if (tune.stage() == FlywheelAutoTune.Stage.VALIDATE) {
                validationTicks++;
                if (validationSpike && !injected && validationTicks == 260) {
                    measured += 35; // A single raw outlier MUST fail strict +/-10 validation.
                    injected = true;
                }
            }
            position += velocity * dt;
            String comparison = tune.comparison();
            double fittedKS = tune.kS(), fittedKV = tune.kV();
            double fast=estimate60.update(i * dt, (int)Math.round(position));
            double slow=estimate100.update(i * dt, (int)Math.round(position));
            if(positionFeedback) {
                // Native velocity remains coarse while signed position retains individual counts.
                tune.updatePosition(i*dt,i*dt,-(int)Math.round(position),
                        -20*Math.rint(measured/20),-1,battery,fast,slow);
            } else tune.update(i * dt, measured, battery, fast, slow);
            if (comparison.equals("PVS") && tune.comparison().equals("KI")) {
                near(tune.kS(), fittedKS, 0); near(tune.kV(), fittedKV, 0);
                near(tune.integralVolts(), 0, 0);
                check(tune.trials().stream().filter(t -> t.stage == FlywheelAutoTune.Stage.SEARCH
                        || t.stage == FlywheelAutoTune.Stage.REPEAT).count()
                        == 6 * tune.profile().candidatePCount(),
                        "Handoff preserves all P trials without rerunning or clearing the fit");
            }
            check(tune.power() >= 0 && tune.power() <= 1, "Power must stay bounded");
        }
        return tune;
    }

    /** Transfer-like plant (KS 1.13, KV .00408) run with the TRANSFER profile, P-only, position feedback. */
    private static FlywheelAutoTune simulateTransfer(double battery) {
        return simulateTransfer(battery, 1.13, 0);
    }

    /** wobbleVolts: drag that rises and falls once every 300 encoder ticks, like noodles rubbing. */
    private static FlywheelAutoTune simulateTransfer(double battery, double ks, double wobbleVolts) {
        FlywheelAutoTune tune = new FlywheelAutoTune();
        tune.setProfile(FlywheelAutoTune.TRANSFER);
        tune.startPosition(0);
        double velocity = 0, position = 0;
        FlywheelPositionVelocity estimate60 = new FlywheelPositionVelocity(.060);
        FlywheelPositionVelocity estimate100 = new FlywheelPositionVelocity(.100);
        estimate60.update(0, 0); estimate100.update(0, 0);
        for (int i = 1; i < 40000 && tune.active(); i++) {
            double dt = .02;
            double drag = ks + wobbleVolts * Math.sin(2 * Math.PI * position / 300);
            double equilibrium = Math.max(0, (tune.power() * battery - drag) / .00408);
            velocity += (equilibrium - velocity) * (1 - Math.exp(-dt / .12));
            position += velocity * dt;
            double measured = velocity + 1.5 * Math.sin(i * .61);
            double fast = estimate60.update(i * dt, (int) Math.round(position));
            double slow = estimate100.update(i * dt, (int) Math.round(position));
            tune.updatePosition(i * dt, i * dt, (int) Math.round(position), 20 * Math.rint(measured / 20), 1,
                    battery, fast, slow);
            check(tune.power() >= 0 && tune.power() <= 1, "Transfer power must stay bounded");
        }
        return tune;
    }

    private static void update(FlywheelAutoTune tune, double now, double raw, double battery) {
        tune.update(now, raw, battery, raw, raw);
    }

    public static void main(String[] args) {
        FlywheelAutoTune positionRun=simulate(false,12,.08,true,true);
        check(positionRun.stage()==FlywheelAutoTune.Stage.COMPLETE && positionRun.passed(),positionRun.report());
        check(positionRun.report().contains("feedback=POSITION_200MS")
                && positionRun.report().contains("candidate_P,") && positionRun.report().contains("candidate_I,"),
                "Real combined tuning uses shared position feedback and reports both searches");
        check(positionRun.trials().stream().filter(t->t.stage==FlywheelAutoTune.Stage.VALIDATE).count()==6,
                "Validate the selected tuple with delayed position feedback");
        near(positionRun.power(),0,0);
        FlywheelAutoTune combined = simulate(false, 12, .08, true);
        check(combined.stage() == FlywheelAutoTune.Stage.COMPLETE && combined.passed(), combined.report());
        // The closed-loop trim folds the .08 V load into KS, so the simulated plant needs no integral;
        // P must still win for step recovery.
        check(combined.kP() > 0, "Combined run selects feedback for step recovery: " + combined.report());
        near(combined.kS(), 1.08, .03);
        for (double ki : new double[]{0, .01, .03, .06}) {
            long count = combined.trials().stream().filter(t -> t.integralComparison
                    && (t.stage == FlywheelAutoTune.Stage.SEARCH || t.stage == FlywheelAutoTune.Stage.REPEAT)
                    && t.kI == ki && t.kP == combined.kP()).count();
            check(count == 6, "Every KI candidate uses the winning KP for all six comparisons");
        }
        check(combined.trials().stream().filter(t -> t.stage == FlywheelAutoTune.Stage.VALIDATE).count() == 6
                && combined.trials().stream().filter(t -> t.stage == FlywheelAutoTune.Stage.VALIDATE)
                .allMatch(t -> t.integralComparison && t.kP == combined.kP() && t.kI == combined.kI()),
                "Validate the complete winning tuple once, after KI selection");
        check(combined.report().contains("candidate_P,") && combined.report().contains("candidate_I,"),
                "One report retains both score tables and phase-labelled trials");
        near(combined.power(), 0, 0); near(combined.integralVolts(), 0, 0);
        combined.startCombined(1000);
        check(combined.trials().isEmpty() && combined.comparison().equals("PVS")
                && !combined.report().contains("candidate_I,"), "Restart clears previous handoff and scores");
        near(combined.kP(), 0, 0); near(combined.kI(), 0, 0);
        combined.abort("operator");
        check(!combined.active() && !combined.passed(), "Combined abort never reports a pass");
        near(FlywheelVelocityControl.volts(1400, 1350, 1, .005, .01), 8.5, 1e-9);
        near(FlywheelVelocityControl.power(8.5, 12), 8.5 / 12, 1e-9);
        near(FlywheelVelocityControl.power(15, 12), 1, 1e-9);
        near(FlywheelVelocityControl.power(-1, 12), 0, 1e-9);
        near(FlywheelVelocityControl.power(Double.NaN, 12), 0, 1e-9);

        FlywheelAutoTune good = simulate(false, 12);
        check(good.stage() == FlywheelAutoTune.Stage.COMPLETE, good.report());
        check(good.passed(), good.report());
        near(good.kS(), 1, .02);
        near(good.kV(), .005, .00002);
        check(good.trials().stream().filter(t -> t.stage == FlywheelAutoTune.Stage.VALIDATE).count() == 6,
                "All six held-out validation windows must run");
        check(good.trials().stream().anyMatch(t -> t.stage == FlywheelAutoTune.Stage.REPEAT),
                "Must repeat in reverse order before validation");
        near(good.power(), 0, 0);
        for (double p : new double[]{0, .016, .024, .032, .048, .064, .096}) {
            long count = good.trials().stream().filter(t -> (t.stage == FlywheelAutoTune.Stage.SEARCH
                    || t.stage == FlywheelAutoTune.Stage.REPEAT) && t.kP == p).count();
            check(count == 6, "Every P must get six comparison windows");
        }
        check(good.trials().stream().anyMatch(t -> t.recoveryStep && Double.isFinite(t.rawError125)
                && Double.isFinite(t.fastError125) && Double.isFinite(t.slowError250)), "Record raw and estimated step response");
        FlywheelAutoTune loaded = simulate(false, 12, .08);
        // Load friction (.08 V) appears only after characterization. The closed-loop trim must absorb it
        // into KS so the P search is not just compensating feedforward bias.
        check(loaded.passed(), "Loaded run passes: " + loaded.report());
        near(loaded.kS(), 1.08, .03);
        near(loaded.kV(), .005, .00005);
        check(loaded.report().contains("Closed-loop trim USED"), "Trim is reported: " + loaded.report());
        check(loaded.trials().stream().filter(t -> t.stage == FlywheelAutoTune.Stage.TRIM).count() == 4,
                "Trim holds every trim speed once");
        FlywheelAutoTune spiky = simulate(true, 12);
        check(spiky.stage() == FlywheelAutoTune.Stage.COMPLETE, spiky.report());
        check(!spiky.passed(), "A raw spike cannot be hidden by mean/filtered scores");
        check(spiky.trials().stream().anyMatch(t -> t.stage == FlywheelAutoTune.Stage.VALIDATE
                && t.peakError > 10 && t.withinFraction > .95), "Expose peak despite mostly good samples");
        check(spiky.trials().stream().anyMatch(t -> t.stage == FlywheelAutoTune.Stage.VALIDATE
                && t.peakError > 10 && t.slowPeak < t.peakError), "Raw spike must remain visible beside smoother estimate");
        check(spiky.report().contains("diagnostic only") && spiky.report().contains("not ball-impact"),
                "Report must qualify estimates and recovery measurements");
        check(good.report().contains("characterization points >= 1100"), "Report states the shooting-band fit");
        // Curved volts-vs-speed: the fit must be accurate at shooting speeds, not averaged over 4-6 V points.
        double curvature = 3e-7;
        FlywheelAutoTune curved = simulate(false, 12, 0, true, true, curvature);
        check(Double.isFinite(curved.kS()) && Double.isFinite(curved.kV()), "Curved plant still fits: " + curved.report());
        for (double v : new double[]{1200, 1430, 1500, 1570, 1750}) {
            double truth = 1 + .005 * v + curvature * v * v;
            near(curved.kS() + curved.kV() * v, truth, .05);
        }
        double truth1750 = 1 + .005 * 1750 + curvature * 1750 * 1750;
        check(Math.abs(curved.kS() + curved.kV() * 1750 - truth1750)
                        < Math.abs(curved.fullRangeKS() + curved.fullRangeKV() * 1750 - truth1750),
                "Shooting-band fit must beat the all-points fit at the top of the shooting range");
        check(curved.report().contains("predicted_V_at,shooting_band_fit,all_points_fit"),
                "Report compares the shooting-band and all-points predictions");
        // Two-wheel hooded flywheel (run 1796686048670): KS ~ 0 fitted to -0.23 and was rejected.
        // A slightly negative KS is held at 0 and the tune completes; a wildly negative one still fails.
        FlywheelAutoTune frictionless = simulate(false, 12, 0, true, true, 0, -.2);
        check(frictionless.stage() == FlywheelAutoTune.Stage.COMPLETE, "Near-zero KS completes: " + frictionless.report());
        check(frictionless.kS() == 0 && frictionless.report().contains("held KS at 0"), "Negative KS held at 0 and reported");
        near(frictionless.kV(), .005, .0003);
        FlywheelAutoTune broken = simulate(false, 12, 0, true, true, 0, -1.5);
        check(broken.stage() == FlywheelAutoTune.Stage.ABORTED, "Far-negative KS still rejected");
        FlywheelAutoTune transfer = simulateTransfer(12.5);
        check(transfer.stage() == FlywheelAutoTune.Stage.COMPLETE, transfer.report());
        near(transfer.kS(), 1.13, .03);
        near(transfer.kV(), .00408, .00003);
        check(transfer.kI() == 0 && transfer.report().contains("Mechanism profile: transfer"),
                "Transfer run is P-only and labelled");
        check(transfer.trials().stream().filter(t -> t.stage == FlywheelAutoTune.Stage.VALIDATE)
                .allMatch(t -> t.target == 1360 || t.target == 1500 || t.target == 1640),
                "Transfer validates at its own speeds");
        // Noodle-like once-per-turn drag (about 68 ticks/s SD at 6 V, which fails the flywheel limits)
        // must not stop the transfer tune.
        FlywheelAutoTune lumpy = simulateTransfer(12.5, 2.3, 1.5);
        check(lumpy.stage() == FlywheelAutoTune.Stage.COMPLETE, lumpy.report());
        near(lumpy.kS(), 2.3, .1);
        near(lumpy.kV(), .00408, .0001);
        check(lumpy.trials().get(0).testVolts == 6, "Transfer starts at 6 V");
        // A wobble big enough to fail the 80 ticks/s limit no longer stops the transfer tune.
        FlywheelAutoTune veryLumpy = simulateTransfer(12.5, 2.3, 2.5);
        check(veryLumpy.stage() == FlywheelAutoTune.Stage.COMPLETE
                && veryLumpy.report().contains("WOBBLE IGNORED"), veryLumpy.report());
        near(veryLumpy.kS(), 2.3, .2);
        check(good.report().contains("Mechanism profile: flywheel (targets 1430/1500/1570"),
                "Default profile is the wide-range flywheel");
        check(good.trials().stream().filter(t -> t.stage == FlywheelAutoTune.Stage.VALIDATE)
                .allMatch(t -> t.target == 1200 || t.target == 1500 || t.target == 1750),
                "Flywheel validates across the waypoint range");
        // No battery cap: a 10.5 V battery still tunes if the motor can reach the speeds
        // (this plant needs 9.75 V at 1750, the top validation speed).
        FlywheelAutoTune nineVolt = simulate(false, 10.5);
        check(nineVolt.stage() == FlywheelAutoTune.Stage.COMPLETE, "10.5 V battery is no longer refused: " + nineVolt.report());
        check(nineVolt.trials().stream().filter(t -> t.stage == FlywheelAutoTune.Stage.CHARACTERIZE)
                .allMatch(t -> t.testVolts <= 10.5), "Characterization stops at full power");
        // Too weak to reach the shooting speeds: the fit, not a voltage cap, refuses it.
        FlywheelAutoTune lowBattery = simulate(false, 7);
        check(lowBattery.stage() == FlywheelAutoTune.Stage.ABORTED
                && lowBattery.message().contains("Feedforward fit rejected"), "Reject a wheel that cannot reach the targets");
        near(lowBattery.power(), 0, 0);

        FlywheelAutoTune invalid = new FlywheelAutoTune();
        invalid.start(0);
        update(invalid, .02, Double.NaN, 12);
        check(invalid.stage() == FlywheelAutoTune.Stage.ABORTED, "Reject invalid encoder");
        invalid.start(0);
        update(invalid, .02, 0, Double.NaN);
        check(!invalid.active(), "Reject invalid battery");
        invalid.start(0);
        update(invalid, .3, 0, 12);
        check(!invalid.active(), "Reject stalled event loop");
        invalid.start(0);
        update(invalid, .02, 2001, 12);
        check(!invalid.active(), "Overspeed abort");
        invalid.start(0);
        for (int i = 1; i < 100 && invalid.active(); i++) update(invalid, i * .02, 0, 12);
        check(!invalid.active(), "Stopped encoder under power must abort");
        invalid.start(0);
        for (int i = 1; i < 30 && invalid.active(); i++) update(invalid, i * .02, -100, 12);
        check(!invalid.active(), "Reverse encoder must abort");
        invalid.start(0);
        update(invalid, .02, 100, 12);
        invalid.abort("operator");
        near(invalid.power(), 0, 0);
        check(!invalid.passed(), "Aborted is not a pass");
        // A consistently slow loop cannot produce enough independent samples per window.
        invalid.start(0);
        for (int i = 1; i < 130 && invalid.active(); i++) update(invalid, i * .09, 600, 12);
        check(!invalid.active(), "Reject too few samples even when each gap is below 100 ms");
        // Persistent raw fluctuation must trigger one retry, then rejection, not a false fit.
        invalid.start(0);
        for (int i = 1; i < 1000 && invalid.active(); i++)
            update(invalid, i * .02, 600 + (i % 2 == 0 ? 100 : -100), 12);
        check(!invalid.active() && invalid.trials().size() == 2, "Unsteady characterization retries exactly once");
        invalid.start(0);
        for (int i = 1; i < 500 && invalid.active(); i++)
            invalid.update(i * .02, 600, 12, Double.NaN, 600);
        check(!invalid.active(), "Reject unavailable position estimate during scoring");
        // Reverse gain and speed order must actually occur on the second pass.
        FlywheelAutoTune.Trial firstRepeat = good.trials().stream()
                .filter(t -> t.stage == FlywheelAutoTune.Stage.REPEAT).findFirst().get();
        near(firstRepeat.kP, .096, 0);
        near(firstRepeat.target, 1570, 0);
        for (FlywheelAutoTune.Trial t : good.trials()) {
            if (t.recoveryStep) check(t.stepSampleSeconds >= .125 && t.stepSampleSeconds <= .150,
                    "125ms response must include actual timely sample timestamp");
        }
        invalid.start(0);
        // First flywheel voltage step: 7 s settle + 2 s sample.
        for (int i = 1; i <= 451; i++)
            invalid.update(i * .02, 600, 12, i % 30 == 0 ? Double.NaN : 600, 600);
        check(invalid.active() && invalid.trials().size() == 1,
                "Occasional unavailable short-window estimate should disclose coverage, not abort run");
        check(invalid.trials().get(0).fastSamples < invalid.trials().get(0).samples,
                "Missing estimates must not be silently filled with raw values");
        good.start(1000);
        check(good.trials().isEmpty() && !good.passed(), "Restart must discard previous result");
        near(good.kP(), 0, 0);
        System.out.println("Flywheel shared control, model fit, repeated comparison/step response, raw validation, restart and abort checks passed");
    }
}
