# Turret hold auto tune

Select **Turret | Hold Auto Tune** under Diagnostics. This is a separate,
stationary turret-only test. It uses the same `TurretHoldControl` feedback law as
`Shooting | Field Calibration`, with the existing motor/encoder sign and measured
encoder scale. It does not command the drivetrain, launcher, intake or transfer.
It never changes competition or field-calibration defaults.

## Run

1. Keep the robot stationary with launcher off. Fix slipping teeth before testing.
2. Physically align the turret robot-forward before INIT/START. START captures a
   local zero without resetting the motor encoder. Keep clear of the mechanism.
3. Press START, then release and press **GP1 A**. Buttons held through START are
   ignored until released. The test rejects starting more than 0.5 degrees from
   the captured forward zero or while the turret is moving.
4. Let the automatic sequence finish, roughly five minutes. **GP1 B** immediately
   cancels; Driver Station **STOP** removes power. Restart the OpMode for a new run.
5. Read the validated result on telemetry and its full report before applying gains.

The outer encoder travel limit is **15 degrees in either direction** from the
START zero. Targets stay within **6 degrees** to leave braking room. Power is
capped at **40%**. Reaching either 15-degree boundary removes motor power and
aborts the run. There is no assumed speed cap or velocity-based travel forecast.
Bad sensor values, mode changes, loop gaps above 150 ms and logging failures stop the test.
Software limits remove drive power and use BRAKE; they are not mechanical stops
and cannot guarantee an inertial mechanism never crosses a boundary.

## Automatic sequence

- Sample stationary encoder noise for two seconds. Reject motion during sampling.
- Ramp power in 2% steps every 0.2 seconds, separately in each direction. Detect
  breakaway at 0.5 degrees of travel. Brake between directions and verify the
  expected encoder sign. Stop if no movement occurs below the 40% cap.
- Return near forward zero, then measure the current field-calibration baseline.
- Search proportional gain (`KP`, power per degree), velocity damping (`KD`,
  power per degree/second), minimum drive power and tolerance, one stage at a time.
  Retest the incumbent in each stage; later stages build on earlier winners.
- Exercise the same targets for every candidate: **+2, -2, +6, -6, 0 degrees**,
  2.5 seconds each. Both motion directions and return-to-zero holding are tested.
- Repeat the winning settings through two full sequences. Failed validation
  produces **NO VALIDATED RECOMMENDATION**, rather than publishing a passing result.

The search is bounded coordinate descent, not an exhaustive search or a guarantee
of globally optimal gains. Initial gain candidates are 0.010, 0.025, 0.050 and
0.100; damping candidates are 0, 0.0015, 0.0040 and 0.0080. Minimum-power candidates
are zero, half, all and 115% of measured breakaway, capped at 40%. Tolerance
candidates are 0, 0.10, 0.25 and 0.50 degrees, plus the incumbent for each stage.

The control law is `KP * error - KD * velocity` outside the tolerance. A minimum
drive magnitude applies only when output drives toward the target; it is not
imposed on derivative braking. Inside tolerance the motor gets zero power and
BRAKE remains active. No integral term is added.

All candidates use the same accuracy test: final error within **0.5 degrees**,
speed at most **2 degrees/second**, and at least **0.3 seconds** settled at trial
end. The final 0.75 seconds supplies RMS and worst error. Ranking heavily penalizes
failed trials, then combines residual error, power reversals, motor effort,
overshoot and settling time. The report includes the exact scoring formula and
every completed candidate so recommendations can be reviewed against baseline.
Motor effort means integrated absolute commanded power, not a current or heat
measurement.

## Results and limitations

CSV samples and a `-report.txt` file are saved under the Robot Controller app's
external-files directory in **turret-hold-tuning**. Telemetry displays the exact
CSV path, progress, target, gains, measured breakaway and validation status. CSV
contains time, phase, position, target, velocity, requested/applied power, settings
and battery voltage. Aborted runs retain completed results without recommending
unvalidated settings. Output files are unique per run.

The encoder measures roughly **0.251 degrees per tick**. A 0.05-degree tolerance
adjustment does not establish physical accuracy at that resolution. The test
uses encoder feedback only and cannot detect lost alignment beyond the encoder.
It measures stationary response and holding after target changes, not real
driving disturbances or thermal endurance. Before adopting a recommendation,
verify holding while driving and inspect for oscillation and motor heating.

The recommendation is a `TurretHoldControl.Settings` constructor printed in the
report. Review it before replacing `TurretHoldControl.DEFAULT`; this updates the
MainTeleOp and calibration hold defaults. Calibration's GP1 LB/RB tolerance override remains
local to that OpMode run.

The completed `hold-1660260279` run validated `Settings(0.100, 0.0015, 0.120, 0.25)`
over all ten final trials. These settings are now the shared defaults. Subsequent
tuning runs measure that controller as their baseline.

## Verification

`python3 tests/turret_hold/run.py` exercises the full staged search and repeated
validation with a quantized simulated inertial/friction plant, plus controller
limits, direction checks, frozen feedback, timing faults and cancellation.
`python3 tests/shooting_calibration/run.py` checks the calibration hold, tolerance
buttons, capture/CSV workflow and simulated shooting mechanisms. Compile the
Android entry point with `./gradlew :TeamCode:compileDebugJavaWithJavac --offline`.
