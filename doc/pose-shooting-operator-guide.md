# Pose shooting: operator guide

What it does: the driver presses **GP1 Y** anywhere inside the red scoring region. The robot holds still, aims the turret at the hive cell, chooses a flywheel speed from the distance, and fires the normal paced 4-ball volley. Waypoint shooting (**GP1 LB**, then **GP2 Y**) still works exactly as before. GP1 Y works only after a model has passed validation on the robot.

**Short on time?** You can skip calibration and run **EXPERIMENT** mode, which tests an unvalidated model built from the existing 11 waypoints. It is for supervised evaluation only, and it never reaches MainTeleOp. See [pose-shooting-provisional.md](pose-shooting-provisional.md).

There are three steps. Do them in order. Each step uses the OpMode **Shooting | Pose Model Calibration**, with its mode picked during INIT.

1. **CALIBRATE.** Find the scoring speed range at 5 stations. This makes a *candidate* model.
2. **VALIDATE.** Shoot the candidate at 10 spots, plus the A/B, repeat and bench checks.
3. **MANAGE.** Promote the candidate if validation passed. Revert if needed.

All files live on the Control Hub in `/sdcard/FIRST/shooting-model/`. They survive restarts. A session can stop at any point and resume later.

---

## 1. Before the session (10 min)

- [ ] Battery fully charged, with a spare ready. Change it when the voltage drops below 12.5 V.
- [ ] 4 balls per volley, plus at least 4 spare balls, so loading never waits.
- [ ] People:
  - **Driver** on GP1: drives and presses Y.
  - **Operator** on GP2: authorizes volleys and labels balls.
  - **Spotter**: watches each ball at the cell and calls the result out loud.
- [ ] Tape marks on the field for V1–V10. Positions are robot centre, in inches (field origin bottom-left, +Y toward the hive):

  | Spot | X | Y | | Spot | X | Y |
  |---|---|---|---|---|---|---|
  | V1 | 36.0 | 22.0 | | V6 | 52.0 | 27.0 |
  | V2 | 88.5 | 20.0 | | V7 | 72.0 | 17.0 |
  | V3 | 16.8 | 27.6 | | V8 | 128.6 | 14.2 |
  | V4 | 95.7 | 12.0 | | V9 | 121.0 | 15.0 |
  | V5 | 48.0 | 20.0 | | V10 | 13.0 | 23.0 |

  The telemetry shows how far the robot is from the selected spot. Within about 2 inches is fine; the logged pose is what counts. A shot more than 4 inches from its spot is flagged.
- [ ] Mark the turret's physical **forward** position. A small pen line on the turret and frame works. You need it for the zero check at the end.
- [ ] **Field reference, standalone:** place the robot at (56, 8), facing +Y, with the turret pointing robot-forward. Tap **GP2 A** during INIT and don't touch the turret until START.
- [ ] In INIT, check that the **Storage** line says `OK /sdcard/FIRST/shooting-model`. If it says FAILED, stop and fix that first: nothing can be saved.

## 2. Controls

**Always active**
- GP1 sticks drive.
- GP1 LT intake, RT transfer.
- GP1 BACK stops everything.
- GP1 B or RB reverses.
- GP1 D-pad left/right jogs the turret.

**These cancel any pose shot immediately:**
- the sticks
- GP1 B, BACK, RB or LB
- the GP1 D-pad
- LT or RT
- pressing GP1 Y again

**Labelling a volley** (after every volley, all modes)

| Button (GP2) | Meaning |
|---|---|
| A | ball went **in** |
| D-pad DOWN | **short** |
| D-pad UP | **long** |
| D-pad LEFT / RIGHT | **lateral** miss (left or right of the cell) |
| B | other miss (bounced out, hit the frame, ...) |
| X | did **not fire** |
| LB | undo the last label |
| Y | save (only after all 4 balls are labelled) |
| hold BACK 1 s | discard the volley (nothing is saved) |

Label what the spotter saw, ball by ball. If you are unsure, use **B (other)**. Don't guess short or long: those labels move the speed.

**Telemetry to watch**
- `Pose shot`: SETTLING → AIMING → FIRING → IDLE, plus the last result or the reason it stopped.
- `Model here`: whether a pose shot is possible at the robot's current position, and why not.

## 3. CALIBRATE (about 25–35 min)

1. Pick the station with **GP2 D-pad LEFT/RIGHT**. Start with **S3**, then S2, S4, S1, S5. Neighbouring stations give better starting speeds.
2. Drive until the station line says **IN WINDOW**. It tells you to move FARTHER or CLOSER, measured from the turret pivot to the cell. Point the chassis roughly toward the hive.
3. Load 4 balls. The operator presses **GP2 Y** to authorize and start the volley. It shoots at the "Next volley speed" shown. The robot holds still, aims, and fires on its own.
4. Label the 4 balls, then press **GP2 Y** to save.
5. Repeat until the station shows **CONFIRMED** or **PRECISE**. That usually takes 4–6 volleys; the cap is 8.
6. Do all 5 stations. **None can be skipped.**
   - S1 and S5 must find both edges of the scoring range: a speed that is too slow and one that is too fast.
   - Without S3, the knots are too far apart.
7. When the screen says `Candidate READY`, hold **GP2 BACK+Y for 1.5 s** to save the candidate.

**When a station goes wrong**

| Status | Meaning | What to do |
|---|---|---|
| NOISY | Contradictory results, e.g. a short ball at a faster speed than an in. | Check the ball supply and battery. Hold **GP2 BACK 1 s** to reset that station and redo it. |
| CAPPED | 8 volleys without both edges. | Same as NOISY. Also check that the robot is really in the window. |
| A volley you mislabelled | | Hold **GP2 LB 1 s** to remove that station's last saved volley. |

Calibration may not finish in the time you have. If so, **don't save a candidate** and don't promote anything. Keep using waypoint shooting. Next session, start the OpMode again: saved volleys are kept, so you continue where you stopped.

## 4. VALIDATE (about 20–30 min)

Pick VALIDATE in INIT. It tests the candidate with the same pose-shot flow MainTeleOp uses.

1. Select a spot with **GP2 D-pad LEFT/RIGHT** and drive onto its mark.
2. Load 4 balls and press **GP1 Y**. Label the balls and save with **GP2 Y**.
3. Shoot every spot V1–V10. If a spot scores **2/4 or worse**, it stays in the "Still to shoot" list. Shoot it once more.
   - Every ball counts toward the totals, including retests.
   - A second poor volley at the same spot fails validation.
4. **A/B check.** At WP1 and at WP3, shoot one volley in each mode:
   - **Pose mode:** press GP1 Y.
   - **Waypoint mode:** press GP2 X to switch modes, then GP1 LB to drive to the waypoint, then GP2 Y to fire.
5. **V1R:** at the end, shoot one more volley at V1.
6. **Turret zero check:** jog the turret with the GP1 D-pad until the forward marks line up. Then hold **GP2 BACK+A for 1 s**.
7. **Bench checks:** pick each check with **GP2 D-pad UP/DOWN**, try it, then hold **BACK+X** (pass) or **BACK+B** (fail) for 1 s.

   | Check | How to test it |
   |---|---|
   | CANCEL_STICKS | Press GP1 Y, then move a stick: the shot stops and you are driving again. |
   | CANCEL_B | Same as above, with GP1 B. |
   | CANCEL_Y_AGAIN | Same as above, pressing GP1 Y again. |
   | CANCEL_DPAD | Same as above, with the GP1 D-pad. |
   | PUSH_DURING_FIRE_ABORTS | Gently push the robot during a volley: the feed stops. |
   | OUT_OF_REGION_REFUSED | Press GP1 Y near the hive or far outside the region: it is refused, and nothing moves or spins. |
   | WAYPOINT_LB_UNCHANGED | A normal GP1 LB plus GP2 Y waypoint volley works exactly as before. |

The screen lists each criterion as PASS, FAIL or INCOMPLETE. Validation passes only when **all** pass:
- ≥ 90% in, over at least 40 balls at V1–V10
- shorts ≤ 5% and longs ≤ 5%
- at most 1 lateral miss
- no spot at 2/4 or worse after its retest
- edge spots (V2, V6, V9, V10) ≥ 90%
- equal-distance pairs V1/V2 and V3/V4 consistent with each other
- V8 ≥ 3/4
- pose mode ≥ waypoint mode at WP1 and WP3
- V1R ≥ 3/4
- turret zero within 1°
- 90% of pose volleys have their first ball out within 2.5 s of the button press
- all bench checks passed

## 5. MANAGE: promote and roll back

- **Promote:** hold **GP2 BACK+Y for 2 s**. This only works if the candidate's own validation passed.
  - Validation results belong to one exact model, shown by its fingerprint.
  - If anything about the candidate changed after validation, promotion is refused. That includes knots, target, pivot, turret correction, region or margin.
  - On success, the old validated model becomes "previous", and `ShootingModelBackup.java.txt` is written next to the model.
- **Revert:** hold **GP2 BACK+X for 2 s**. This swaps the validated and previous models, and can be undone the same way.
- **Margin:** hold **GP2 BACK+D-pad UP/DOWN for 1 s** to change how far outside the region shapes GP1 Y is allowed, ±1 inch per change.
  - This creates a new candidate. It **must be validated again** before it can be promoted.
- After promoting, start **MainTeleOp** and check the INIT line `Pose shooting model`. It should show the new version, VALIDATED, and the same fingerprint.

**Compiled backup:** after a successful promotion, copy `/sdcard/FIRST/shooting-model/ShootingModelBackup.java.txt` from the Control Hub. Save it over `TeamCode/.../methods/ShootingModelBackup.java` without editing it, and rebuild.
- The robot uses the backup only if its own validated files are missing, damaged, or older than the backup.
- An unvalidated or edited backup is ignored.

## 6. If something fails

| Situation | What to do |
|---|---|
| Calibration not finished | Nothing changes for competition. Use waypoints. Resume next session. |
| Validation fails | Don't promote. Read which criterion failed: (a) shorts or longs → recalibrate the nearest station (reset it in CALIBRATE, redo it, save a new candidate); (b) lateral misses, or a V1/V2 imbalance → check the turret zero and the cell position before recalibrating; (c) slow latency → note it and tell the programmers. Any new candidate needs a full new validation. |
| MainTeleOp says `Pose shooting model UNAVAILABLE` | GP1 Y does nothing by design. Waypoint shooting works normally. |
| A pose shot stops with a reason | The reason is on the `Pose shot` line and in `teleop-events.csv`. Common causes: robot pushed or still moving, turret could not reach its angle, field reference not confirmed, outside the region. |
| Storage FAILED | Restart the robot. If it still fails, don't calibrate: nothing would be saved. |
| Something looks wrong at competition | Revert in MANAGE, or simply use GP1 LB waypoints. They are unchanged. |
