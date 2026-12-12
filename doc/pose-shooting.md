# Pose shooting: design notes

Operator procedure: [pose-shooting-operator-guide.md](pose-shooting-operator-guide.md).

## Components

| File | Role | Desktop-tested |
|---|---|---|
| `methods/ShootingModel.java` | Immutable model. Holds the cell target (63.6, 54.7), the turret pivot (2.25 in behind centre), the turret correction, the knots (distance → speed), the region polygon and margin. It answers `evaluate(x, y, heading)` with OK, OUT_OF_REGION, EXTRAPOLATION, UNREACHABLE or INVALID_POSE. `problems()` lists everything that blocks competition use. `fingerprint()` is a SHA-256 over every value that affects a shot. | yes |
| `methods/ShootingModelStore.java` | Stores the candidate, validated and previous models as checksummed properties files. Promotion is tied to a fingerprint, revert swaps validated and previous, and the competition selector never returns a candidate. Writes are atomic (temporary file, fsync, rename). It uses java.io only, because java.nio.file needs Android API 26 and the project's minSdk is 24. | yes |
| `methods/ShootingModelFiles.java` | Robot folder: `AppUtil.FIRST_FOLDER/shooting-model` (`/sdcard/FIRST/shooting-model`). | compile only |
| `methods/ShootingModelBackup.java` | Compiled backup. Empty until a model is validated; replaced by the generated `ShootingModelBackup.java.txt` after promotion. | yes (generated source compiles and round-trips byte for byte) |
| `methods/ScoringRangeEstimator.java` | Finds one station's scoring speed range. Steps 30 out from the prior, then 60 after two misses on the same side, then bisects. CONFIRMED when both edges are bracketed within 30, PRECISE within 15. NOISY on contradictions, CAPPED at 8 volleys. | yes; simulated: 100% accepted, 4–5 volleys on average, worst centre error 27 ticks/s at 12 ticks/s of ball-to-ball noise |
| `methods/ShootingCalibrationPlan.java` | Defines stations S1–S5 from the region's required distance range, and their distance windows. The windows are sized so that every placement keeps knot gaps between 4 and 20 in. Also holds the append-only observation log (VOLLEY, RESET, UNDO), starting priors (Dec 11 curve shifted through accepted stations) and knot building. | yes |
| `methods/ShootingValidation.java` | Spots V1–V10, the A/B spots, V1R and the bench checks. Reads the validation log and filters it by fingerprint, then applies all competition criteria. | yes |
| `methods/BallLabels.java` | Per-ball entry with undo. | yes |
| `methods/PoseShootingControl.java` | The SETTLING → AIMING → FIRING state machine. Re-checks readiness on every loop; has cancels and timeouts. | yes (simulated pose, turret and volley) |
| `methods/CalibrationVolleyControl.java` | Adds `setWheelPrepared()` for pre-spin. It switches the wheel off only if it had switched it on itself. | yes |
| `MainTeleOp.java` | Adds GP1 Y. Waypoint paths are unchanged apart from the volley-cancel line, which now skips a pose-owned volley. | compile only |
| `Tests/ShootingModelCalibration.java` | CALIBRATE, VALIDATE and MANAGE modes. | compile only |

## Behaviour that matters

- **Model use.** MainTeleOp loads `selectForCompetition(ShootingModelBackup.TEXT)`. It picks the validated file, then the previous validated file if the current one is unusable, then the compiled backup. The newer version wins, and the robot file wins a tie. If nothing is validated, GP1 Y is refused with the reason shown on screen.
- **What gets locked.** Turret angle and flywheel speed are computed once, from the mean pose of a 150 ms window in which the robot stayed within 1.0 in and 2° of the hold pose and moved slower than 1 in/s and 2°/s. Before that lock, the turret pre-aims and the wheel pre-spins from the live pose, and nothing fires.
- **Fire condition.** The turret must be within 1.5° and slower than 5°/s for 100 ms. The paced volley then waits for the flywheel exactly as before.
- **Checks on every loop.** The sequence stops on any of these:
  - pose invalid
  - field reference or turret zero invalid
  - model removed
  - pushed more than 4 in / 6° while settling
  - moved more than 1.5 in / 2° after the lock
  - turret error above 1.5° for 150 ms while firing
- **Timeouts.** Settle 2 s, aim 2 s, volley start 0.5 s, whole sequence 18 s. The volley's own 15 s limit still applies.
- **Cancels.** Sticks, GP1 B, BACK, RB, LB, D-pad, LT/RT, and GP1 Y again. Existing interlocks are unchanged: BACK stop-all, B/RB reverse, the manual-turret feed cancel, and the paced-feed fault shutdown.
- **Speed may fall with distance.** With a fixed launch angle the ball still has to climb at short range. The Dec 11 waypoint bank shows 37.6 in needing more than 42–48 in. So the model limits the slope between knots to ±15 ticks/s per inch instead of requiring speed to rise with distance.

## Required coverage

The default region is the hull of waypoints 6, 5, 11, 4, 8 and 7, with a 4 in margin. With the chassis within ±45° of facing the cell, knots must cover pivot distances of **29.5–82.7 in**. S1 must sit at or inside 29.5 in, and S5 at or beyond 82.7 in.

## Files on the robot (`/sdcard/FIRST/shooting-model`)

- `model-candidate.properties`
- `model-validated.properties`
- `model-validated-previous.properties`
- `observations.csv` (calibration)
- `validation.csv`
- `teleop-events.csv`
- `ShootingModelBackup.java.txt`
- `storage-probe.txt`

## Not yet verified on the robot

- Writing, renaming and fsync in `/sdcard/FIRST/shooting-model`. The calibration OpMode's INIT `Storage` line checks this.
- The physical turret pivot offset (2.25 in, not measured) and the turret sign convention in the new aiming path.
- Pedro `hold()` stiffness: whether the 1 in / 2° settle and 1.5 in / 2° drift limits are realistic while firing.
- Latency, cancels, and every validation criterion with real balls.
