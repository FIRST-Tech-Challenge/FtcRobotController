# Automatic flywheel comparison (combined PVS and KI with POSITION_200MS)

Select **Flywheel | Automatic Retune** in **Diagnostics**. Deploy the updated
code before running it. **A now starts the complete PVS-to-KI sequence.** The
separate X-button PI baseline has been removed. The output folder is unchanged.

This version follows the first hardware run, whose raw velocity readings were
all multiples of 20 ticks/second. At a 1,407 target, 1,400 passes a position200 ±10 test
and 1,420 fails it; that alone does not prove a physical 20-tick speed swing.
The current run controls and scores the 200 ms position slope, logs native velocity
and 60/100 ms diagnostic slopes, and repeats candidates across three speeds.

**Feedback now uses the shared 200 ms position-derived velocity, also installed in production Launcher.**
Raw SDK velocity remains available for fast contact detection, transient recovery and diagnostics.
The 60/100 ms estimates remain diagnostic only. Candidate gains are never installed automatically.
A smoother estimate is not proof of tighter instantaneous wheel-speed control.
Existing Launcher gains are initial values from raw-feedback tuning; rerun this complete sequence
before evaluating shots on the new feedback.


## One run: PVS search followed by KI search

After the LB direction check, release LB and let the wheel stop, then press
**G1 A** once. The run fits KS/KV, compares P candidates in both directions,
and hands the fitted KS/KV and winning KP directly to the KI search. No copied
baseline, re-push, second button press or separate run is needed. All trial
history and the feedforward fit are preserved across the handoff; integral state
and candidate scores reset for the KI search. Final validation runs once, after
the complete tuple has been selected. Expect roughly **9–11 minutes**, depending
on characterization length and retries. The absolute runtime ceiling is 15 minutes.

Both candidate score tables and all trial rows appear in one report. The raw CSV
and trial table include a `comparison` column (`PVS` or `KI`), including KI=0
trials, which otherwise look similar to P-only trials. Telemetry shows both the
comparison and the SEARCH/REPEAT/VALIDATE stage.

The previous separate PI run
`flywheel-1796339219944` tested the new baseline and selected **kI = 0.030**.
The subsequent combined POSITION_200MS run `flywheel-1796342986191` selected
**kS = 1.8167499, kV = 0.004703462, kP = 0.032, kI = 0.030**. Production `Launcher`
now uses these candidate gains for the next ball-loaded stage. Its six unloaded
validation windows passed smooth +/-10, with RMS 1.94 ticks/s. Ball-impact recovery,
contact counts, hit consistency and integral headroom still require verification.

It compares **kI = 0, 0.01, 0.03, 0.06**, each at 1,337 / 1,407 / 1,477 ticks/s,
then repeats with reversed gain and speed order. Each comparison settles 3 s
and scores 5 s. The winner gets six additional 10-second validation windows.
The zero-I candidate is the baseline comparison under the current battery and
motor conditions. kI units are volts per ((ticks/second) × second).

Integral correction uses measured elapsed time and the selected control velocity error. It is
limited to **±0.4 V**, integrates only within **±50 ticks/s**, and stops accumulating
when error would drive the commanded voltage further beyond 0 V or battery
voltage. It can unwind when error reverses. I resets on restart, stop, abort,
each new candidate/pass, and target jumps over 50 ticks/s.
It also resets before final validation. This logic is tuner-only.

Candidate scoring adds **absolute mean feedback error** to the P-comparison score
below, emphasizing the persistent average bias. Near-ties favor
smaller kI. This is still an experiment: a lower steady bias does not establish
125 ms ball recovery. Fast SDK and all position-derived velocity traces remain
visible. The report includes kI and end/peak integral voltage per trial; the CSV
logs kI and the previous integral-voltage command each loop.

**B** aborts the combined run; STOP stops motors and saves the results. After the
run finishes, send the newest CSV and matching report, even if position200 ±10 says
NOT MET. No competition gains or control behavior are changed automatically.

## Operator steps

1. Remove all balls and keep the robot stationary. INIT, then START.
2. With the wheel stopped, hold **G1 LB** until direction is learned. Verify
   physical shooting direction. The check uses `Launcher.MOTOR0_POWER_SIGN`
   and runs at 25% power for at most 3 seconds.
3. Release LB, let the wheel stop, then press **G1 A** once.
4. Expect roughly **9–11 minutes** for the combined run. **B** aborts;
   OpMode **STOP** stops all three motors. Intake and transfer stay off throughout.
5. Collect the new CSV and matching `-report.txt`. The report identifies itself
   as **Flywheel measurement comparison v4 combined**. Send both for review even if the
   position200 ±10 result is NOT MET. Finished runs have already saved their files;
   stopping the OpMode does not remove them.

Each fresh A run starts with no assumed gains and creates new files. Earlier
logs are preserved. A direction check may be required again after an abort.

## Sequence

| Phase | Procedure |
| --- | --- |
| CHARACTERIZE | Start at 4 V, increase by 0.5 V. At each voltage, settle 5 s and capture 2 s. Fit feedforward after at least 5 points and reaching 1,550 ticks/s. |
| PVS SEARCH | Test P = 0, .002, .004, .008, .016, .032, in that order. For each P, test 1,337 → 1,407 → 1,477 ticks/s. Settle 3 s and score 3 s at each speed. |
| PVS REPEAT | Reverse P order and speed order. Select the winner using all six windows per gain. Preserve KS/KV/KP and continue directly to KI SEARCH. |
| KI SEARCH / REPEAT | Test I = 0, .01, .03, .06, then reverse gain and speed order. Settle 3 s and score 5 s at each speed, keeping the winning KS/KV/KP fixed. |
| KI VALIDATE | Run the winning complete tuple at 1,337 → 1,407 → 1,477 → 1,407 → 1,337 → 1,477, settling 3 s and scoring 10 s at each speed. |

The fit still uses position-derived mean speeds and estimated voltage; it requires coverage
of the shooting range, at least 200 ticks/s spread, R² ≥ .95 and residual RMS
≤ .30 V. An unstable voltage sample gets one retry. The position estimates
provide an independent calculation from the same encoder for comparison;
they are not independent physical sensors.

## Position estimates and timing

Each estimate fits a line to encoder position versus monotonic time within a
trailing 60 ms or 100 ms window. It needs at least four points spanning 75% of
that window. Signed counter rollover is handled; implausible position jumps,
nonmonotonic timestamps or gaps over 100 ms reset its history. No motor encoder
reset is issued. Raw SDK position is logged, while the computed velocities are
multiplied by the direction-check encoder sign.

Position and velocity read midpoint timestamps and read durations are logged.
These are host approximations, **not hardware sample timestamps**. Bulk caches
are cleared once per loop to avoid carrying stale data from a prior OpMode.
The CSV also includes actual estimator window spans and observation-center
ages. At regular sampling, the center age is approximately 30 ms or 50 ms;
this is not a measured total sensor latency. Read latency, sample availability,
and smoothing all matter when interpreting a short disturbance.

Unavailable estimates remain `NaN` in the CSV. Per-window report sample counts
show coverage for each estimate; they are never replaced with raw values. Each
scored window requires at least 50 raw samples, at least 50 valid samples per
estimate, and at least 90% estimate coverage. Brief missing windows therefore
remain visible without automatically aborting an otherwise useful run.

## Candidate selection and recovery measurements

Each comparison's score is:

```text
feedback RMS error + 0.05 * feedback peak error
    + 0.05 * abs(feedback error near 125 ms after a same-gain target step)
```

The last term is included only when P stays the same while the target changes.
All six scores are averaged per candidate. Lower P is preferred for differences
under 0.5 score units. A candidate is rejected if any comparison has >2% output
clipping, >150 ticks/s steady feedback peak error, invalid score, or its first sample at
or after 125 ms arrives later than 150 ms. This avoids rewarding a later sample
as though it were a 125 ms measurement. Actual response sample times are saved.

For each same-gain target step, the report includes position200, 60 ms and 100 ms errors
at the first sample at/after **125 ms and 250 ms**. Full transients remain in the
CSV, including the portions excluded from steady scoring. Position200 settling time
is still the first continuous 0.25 s within ±10; `NaN` means never observed.
That statistic is not a 125 ms readiness criterion.

**Target-step response is not ball-impact recovery.** It helps compare response
and estimator delay, but does not establish that the next ball can fire at
125 ms. A ball test is still needed after reviewing these results.

## Results

The final status is **COMPARISON COMPLETE**, followed by the position200 ±10 diagnostic
result. The position200 result remains strict: every scored validation sample must be within
±10, with no clipped commands in those windows. This applies to an averaged position-derived signal; PASS does not establish instantaneous wheel-speed accuracy.

Each trial lists position200 mean/SD, mean error, RMS, peak, fraction within ±10,
clipping, maximum loop gap and settling time. Separate columns list the 60 ms
and 100 ms estimate mean errors, RMS, peaks, fractions within ±10 and sample
counts. Do not interpret an estimate's smaller peak as an instantaneous ±10
pass; a short dip can be attenuated or delayed by a trailing window.
Characterization has no velocity target, so its error columns are not useful
tracking scores. Use speed SD, mean speed and fit residual for that phase.

The routine aborts on insufficient samples/coverage, a trial loop gap over
100 ms, invalid data, sustained encoder reversal/stall, >2,000 ticks/s, or an
15-minute combined runtime. It refuses characterization above 11 V or 90% of measured
battery voltage. B/STOP remove power, and logs are saved on normal completion,
abort, and STOP. A forced app crash can lose the last buffered data.
This update enables smooth feedback and fast transient recovery in both tuning and production.
Cold/invalid position windows never fall back to raw as if it were a high-resolution measurement.

## Retrieve and use results

Telemetry shows the exact device file path, normally:

```text
/sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/flywheel-tuning/
```

Retrieve the newest matching CSV/report pair using Android Studio Device
Explorer or `adb pull`. Logs include raw position, all three velocity signals,
read timestamps/durations, window spans/center ages, target, gains, battery and
previous commanded voltage/power. Estimated applied voltage is duty cycle ×
battery, not a direct motor-terminal measurement. Files flush every second.

Candidate gains are not installed automatically. Review the combined result before
applying gains, then validate under normal robot loop workload, another battery state,
and actual ball impacts. Launcher, the manual tuner, PI Recovery Test and Automatic
Retune share `FlywheelFeedback` (position slope plus the fast-recovery selection).
Every primary reading, readiness calculation and tuning score uses position200.
Fast contact sensing remains distinct from the smooth speed measurement.

## Desktop verification

```sh
python3 tests/flywheel/run.py
python3 tests/flywheel/check_compile.py
```

Tests cover repeated comparisons, raw spikes alongside smoother estimates,
missing estimate coverage, target-step reporting, restart/fault behavior,
position quantization, irregular timing, signed rollover, resets, and estimator
delay/attenuation of short dips, integral anti-windup/bounds/reset/time scaling,
and simulated correction of a persistent speed offset. Compilation checks use cached FTC 12.0.0 and
Android dependencies. Hardware accuracy and recovery remain to be measured.

## Smooth measurement and fast recovery

`FlywheelFeedback` fits position versus monotonic read-midpoint time over 200 ms.
It needs at least four observations spanning 150 ms to initialize. Counter rollover
is handled; clock gaps over 100 ms, nonmonotonic time or implausible position jumps
invalidate the window. Invalid production feedback stops flywheel output and blocks
automatic feeding until the measurement is rebuilt. An active tuning run aborts
on lost feedback instead of silently mixing measurement methods.

During a large target error (60 ticks/s or more on the fast SDK signal), control
responds using fast feedback. It returns to position200 regulation only after at
least 200 ms since the last large fast error and both channels are within 25 ticks/s
of target. The same voltage-model PI controller, output bounds and anti-windup
remain active through the transition. These thresholds are initial settings to
verify with real ball impacts, not evidence of physical contact accuracy.

The final report says `feedback=POSITION_200MS`. Primary score/error/settling
columns now refer to smooth feedback. The CSV keeps `raw_ticks_s` as the native
fast trace; appended `previous_position200_ticks_s`, `previous_control_ticks_s`,
`previous_position200_center_age_ms` and `previous_fast_recovery` identify the
previous loop's feedback and control selection, consistent with the previous
voltage/power columns. These are not same-time instantaneous speed measurements.

Paced shooting detects contact from the fast channel. Both feed motors pause at
contact; recovery requires 200 ms elapsed and an actual oldest-sample timestamp
at or after detected contact (not just an elapsed timer), both velocities
within 25 ticks/s, and the 50 ms recovery dwell. Recovery has no deadline: feeding stays paused until recovery is confirmed or the request ends.
The separate overall volley limit and operator cancellation still apply.
Manual intake/transfer controls remain operator overrides. Volley Consistency
logs smooth, fast and selected control velocity, and uses fast data for contact
and dip statistics. Compare detected contacts against actual balls fired.
