# Volley Consistency Test

**OpMode:** `Volley Consistency Test` (TeleOp list, group Diagnostics).

This stage validates four-ball **paced** volleys using the production controller. Each detected
contact stops transfer and intake until fresh feedback confirms recovery. Every ball gets
an outcome label so the results show which ball misses and how. All plans use paced firing.

## Before you start

Current candidate gains come from combined POSITION_200MS run `flywheel-1796342986191`:
`KS=1.8167499, KV=0.004703462, KP=0.032, KI=0.030`. INIT telemetry shows the tuple;
runtime telemetry shows integral trim and remaining margin to its +/-0.4 V limit.
The unloaded run approached the negative trim limit, so review that margin under load.
These shared Launcher gains also apply to MainTeleOp and field calibration.

- Charge the battery, and put the robot at one marked spot. Don't move it during the test.
- **Recorder:** film the hive *and* the robot's LED. The LED shows what the code detected:
  white = feeding started, then red / yellow / green / blue for detected balls 1–4,
  violet = an extra detection.
- **Operator:** Gamepad 2. Gamepad 1 is only for setup and abort.

## Setup (INIT)

| Control | Action |
| --- | --- |
| G1 D-pad RIGHT | Choose the plan: **PACED VALIDATION** (default; run this first), **SPACING SWEEP**, **BALL ID**, **SPEED SWEEP** |
| G1 D-pad UP / DOWN | Flywheel target ±10 ticks/s (default 1427, the centred match speed) |

| Plan | What it compares |
| --- | --- |
| PACED VALIDATION | 12 paced volleys at transfer 1440 ticks/s |
| SPACING SWEEP | Paced feed at transfer speeds 1440 / 1000 / 720, four volleys each |
| BALL ID | Whether misses follow a particular **ball** or a particular **tunnel position** |
| SPEED SWEEP | Flywheel target at base, base+20 and base+40, to centre shots in the hive |

Each plan runs 12 volleys of 4 balls, with sweep conditions interleaved to reduce battery-order bias.

### SPEED SWEEP plan

Select it with G1 D-pad RIGHT pressed **three times** in INIT. The base target is the INIT
setting (default 1427; G1 D-pad UP/DOWN changes it by 10). The Driver Station shows
**Flywheel target this volley**. While you load, the flywheel already spins up to that target.

Load, fire and label as usual. Labeling SHORT and LONG carefully matters most in this plan.
The report's **Outcome by condition** table lists hits, shorts and longs for each target.
The best target has the most hits, with shorts and longs roughly balanced. If the best
target is at the top (+40) and balls still land short, raise the base in INIT and run again.

### BALL ID plan

1. Number your four balls 1–4 with a marker, somewhere you can read while loading.
2. Before each volley, the Driver Station shows **LOAD ORDER**, for example `#2 then #3 then #1 then #4`.
   Collect the balls in that order. The first ball loaded is the one closest to the flywheel,
   so it fires first. If your tunnel works the other way round, tell us before running.
3. Label the balls in **firing order**, as in the other plans.

The order rotates, so every ball fires from every position 3 times. The report adds a
**By ball number** table (hits, shorts, longs and average flywheel dip for each ball). The
`PACED-1440` row still shows hits by firing position. If one ball misses much more than the
others, that ball is the problem. If one position misses more, look at the mechanism.

## Each volley

START pre-spins the flywheel. Keep hands clear of the mechanism while loading.


1. **LOAD:** hold G2 LEFT TRIGGER until 4 balls are in the tunnel.
2. Recorder: say the volley number out loud. Operator: press **G2 A**.
3. The volley ends by itself about 0.5 s after the 4th detected ball. G2 A ends it early;
   G1 B aborts and repeats the volley.
4. **LABEL** each ball in firing order (G2):

| Button | Label |
| --- | --- |
| A | HIT |
| D-pad DOWN / UP | SHORT / LONG |
| D-pad LEFT / RIGHT | LEFT / RIGHT |
| B | MISS (anything else) |
| X | NOT FIRED (stayed in the tunnel) |
| LB | Undo the last label |
| Y | Save (after 4 labels) |
| BACK | Invalid volley; repeat it |

The hit counts for each condition are shown live on the Driver Station.
Driver Station STOP stops all shooting motors. Recovery has no deadline; an unrecovered
wheel keeps feeding paused. Storage faults stop all shooting motors and end the run with
an explicit fault. Partial logs remain available.
The six-second volley limit can produce a partial volley; label balls left inside as NOT FIRED.

## Files to send back

They're in the robot's `flywheel-tuning` folder, the same folder as the stored-batch tests:

- `volley-consistency-<time>-report.txt`: summary by condition and ball number
- `volley-consistency-<time>-balls.csv`: one row per ball (label, wheel speed at contact, dip, recovery)
- `volley-consistency-<time>.csv`: every loop

Please include the video. It lets us check that the detected balls (LED colors) matched the real ones.

## What changed in competition code

- **Faster loop everywhere:** MainTeleOp and every auto now use MANUAL bulk caching and share
  one battery reading, limited to 10 per second. The old code sent up to about 8 voltage commands
  per loop, and the logs showed 30–45 ms loops. The simulated test OpMode runs at about 10 ms per loop.
- **Paced feed is the shared automatic default** for MainTeleOp and autonomous shooting.
  Manual feed overrides retain unconditional operator control.
- The transfer motor now **brakes** at zero power, so a paced stop holds the next ball in place.
- Autos set the LED once in `init()` instead of writing a random color every loop.
- `Launcher.getFlywheelVelo()` / `ballWasShot()` now use the sign-corrected speed. Before, they
  read the raw negative encoder value, so `ballWasShot()` could never be true.

## Speed centring result

The SPEED SWEEP at targets 1397 / 1417 / 1437 gave shorts 5 / 3 / 2 and longs 0 / 0 / 2. With
earlier runs at 1407 (15 short, 3 long out of 72), this showed shots centred too short. The match
distance curve (`Launcher.DISTANCE_CURVE_OFFSET`) was raised from 1407 to **1427**. This moves
the whole curve up by 20 at every distance. The test OpMode now uses 1427 as its default base.

## POSITION_200MS feedback update

Launcher and Automatic Retune now share a 200 ms position-derived velocity estimate
for steady regulation and readiness, with fast SDK feedback during transients.
Shot counting still uses the fast channel. After contact, paced feeding waits for
a fresh 200 ms post-contact window, both channels within 25 ticks/s and the 50 ms
recovery dwell. Recovery has no deadline; feeding stays paused until recovery is confirmed or the request ends.
Warmup or stale position feedback blocks automatic feeding.

The sample CSV's primary `flywheel_ticks_s` is now smooth; appended columns retain
fast speed, selected control speed, estimator span and observation-center age.
Ball-contact dip statistics use the fast channel. Do not compare new smoothed
primary peaks against old raw peaks as if they measured the same signal.
