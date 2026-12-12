# Provisional pose-shooting model (EXPERIMENTAL, UNVALIDATED)

This is a quick way to see whether geometric aim plus a distance→speed curve can shoot well from places you never recorded. It does this without running the full calibration procedure first.

## What it is

- **Speeds:** a quadratic least-squares fit of the 11 Dec 11 waypoint speeds against turret-pivot distance. The fit is sampled as 5 knots spanning the waypoints' own distances.
- **Aim:** geometric, toward the cell centre (63.6, 54.7), from a pivot 2.25 in behind the robot centre.
- **Shots it refuses:** anything outside the waypoints' distance range by more than 2 in (pivot distance 35.6–79.7 in), and anything outside the region.
- **How it is built:** `methods/ProvisionalShootingModel.java` builds it from `ShootingWaypoints.ALL` at runtime. No file is involved.

**Where it can never be used:**
- MainTeleOp never loads it, so GP1 Y stays unavailable there.
- It is never written to the model files.
- `ShootingModelStore.promote` refuses any model marked provisional.

Its results go only to `/sdcard/FIRST/shooting-model/experiment.csv`, which is kept apart from validation evidence.

## Offline evaluation (desktop)

```
PROVISIONAL MODEL (UNVALIDATED) 5fa349313be5d365
Knots (pivot in -> ticks/s): 37.6->1492 47.6->1484 57.7->1513 67.7->1579 77.7->1681
Speeds served for 35.6-79.7 in; refused outside.
Waypoint  dist  recorded  model  LOO-err | turret rec  geo  diff  lateral@cell
WP1     41.9     1464    1489     +24 |      -3.3  -8.4  -5.1   -3.8 in
WP2     45.5     1472    1486     +12 |      24.5  19.5  -5.0   -4.0 in
WP3     64.9     1579    1561     -28 |      53.8  51.7  -2.1   -2.4 in
WP4     77.7     1681    1681      -3 |      58.8  58.3  -0.5   -0.7 in
WP5     47.9     1471    1485     +15 |     -33.3 -33.0  +0.3   +0.3 in
WP6     60.2     1523    1529      +4 |     -47.0 -47.9  -1.0   -1.0 in
WP7     55.3     1518    1506     -19 |     -58.1 -56.6  +1.4   +1.4 in
WP8     40.2     1487    1490      -1 |     -36.1 -36.4  -0.3   -0.2 in
WP9     37.6     1501    1492     -16 |      -2.3   0.8  +3.1   +2.0 in
WP10    46.2     1510    1485     -31 |      31.6  34.2  +2.6   +2.1 in
WP11    64.1     1522    1555     +36 |      47.5  53.2  +5.7   +6.4 in
Leave-one-out speed error: RMS 21, max 36 ticks/s
Uncalibrated spots (heading 90):
V1   ( 36.0, 22.0) d= 44.5 turret= -38.3 speed 1486
V2   ( 88.5, 20.0) d= 44.6 turret=  34.0 speed 1486
V3   ( 16.8, 27.6) d= 55.2 turret= -57.9 speed 1506
V4   ( 95.7, 12.0) d= 55.2 turret=  35.5 speed 1506
V5   ( 48.0, 20.0) d= 40.1 turret= -22.9 speed 1490
V6   ( 52.0, 27.0) d= 32.1 turret= -21.2 EXTRAPOLATION
V7   ( 72.0, 17.0) d= 40.8 turret=  11.9 speed 1489
V8   (128.6, 14.2) d= 77.8 turret=  56.7 speed 1682
V9   (121.0, 15.0) d= 71.1 turret=  53.8 speed 1614
V10  ( 13.0, 23.0) d= 60.9 turret= -56.1 speed 1534
Model problems (why it cannot be a competition model): [Closest knot 37.6 in does not cover region minimum 29.5 in, Farthest knot 77.7 in does not cover region maximum 82.7 in]
```

**Reading this:**

- **Speed.** Leave-one-out error is the error when each waypoint is predicted from the other 10. It is RMS 21 and at most 36 ticks/s.
  - A scoring range is roughly 70 ticks/s wide, so about ±35 from its centre. Most predictions should land inside it; points like WP10 and WP11 are near the edge.
  - Caveat: each recorded speed is "a speed that scored", not the middle of the range. So the true error relative to the range centre is unknown. This is what the robot test measures.
- **Aim.** The geometric aim differs from the recorded (scoring) turret angles by at most 6.4 in at the cell. The cell is about 20 in wide. The recorded angles were spread around the centre rather than exact, so those differences are mostly recording scatter, not model error.
  - The pattern is worth watching. WP1 and WP2 are about 5° right of the recorded angles. WP9–11, which were recorded with headings of about 80–83°, are 3–6° left. If lateral misses show the same split, suspect the heading or turret zero, not the speeds.
- **Spot coverage.** V6 (32 in) is refused, because it is closer than any recorded waypoint. All other validation spots get a speed. V8 (77.8 in) is just past the last knot, inside the 2 in allowance.

## Testing it in MainTeleOp (GP1 D-pad UP)

MainTeleOp can now use this model too, but only when you switch it on, and only while no validated model exists. A validated model always takes over automatically.

1. **INIT:** set the field reference as usual. Either run RED Auto first, or place the robot at (56, 8) facing +Y with the turret forward and tap GP2 A. The INIT line `Pose shooting model (GP1 Y)` should read `EXPERIMENTAL (no validated model) 5fa349313be5d365`.
2. **START.** Pose shooting is **OFF**, and everything behaves as the waypoint-only TeleOp.
3. **Press GP1 D-pad UP.** The status reads `Pose shooting (GP1 Y) ON with EXPERIMENTAL UNVALIDATED model`, and a banner `*** EXPERIMENTAL UNVALIDATED MODEL ***` appears.
4. **Drive anywhere in the red scoring area, load 4 balls, release the sticks, and press GP1 Y.** The robot holds still, the turret aims and the flywheel spins up (SETTLING → AIMING), then it fires the normal 4-ball volley (FIRING). Watch the `Pose shot` line.
5. **Before pressing Y, check `Pose shot here`:**
   - `OK d=… speed …` means it will shoot.
   - `EXTRAPOLATION` means you are closer than about 35.6 in or farther than about 79.7 in from the cell.
   - `OUT OF REGION` means you are outside the scoring area.

   In both of the last two cases GP1 Y is refused and nothing moves.
6. **To stop a pose shot:** press GP1 Y again, move a stick, or press GP1 B, BACK, RB, LB, D-pad, LT or RT. Pressing D-pad UP (OFF) also stops it.
7. **Press GP1 D-pad UP again** to return to waypoint-only. Waypoints (GP1 LB, then GP2 Y) work the same either way.

Each start, stop, refusal and reason is logged to `/sdcard/FIRST/shooting-model/teleop-events.csv`. MainTeleOp has no ball labelling, so keep score by hand, or use EXPERIMENT mode (below) to get recorded per-ball results.

**Before a competition:** leave pose shooting OFF (it starts OFF every match). Don't use the experimental model in a match unless you've decided to accept that risk.

## Supervised robot test (about 20 min)

Use **Shooting | Pose Model Calibration**, and pick **EXPERIMENT** in INIT with the GP1 D-pad. It runs the same pose-shot flow and the same interlocks, readiness checks, cancels and timeouts as MainTeleOp. Telemetry shows a banner reading *EXPERIMENTAL UNVALIDATED MODEL*. Controls and labelling are the same as VALIDATE (see the operator guide).

1. **A/B check (16 balls).** At WP1 and WP3, shoot one volley in pose mode (GP1 Y). Then switch with GP2 X and shoot one volley in waypoint mode (GP1 LB, then GP2 Y).
2. **Uncalibrated spots (32 balls).** Shoot one volley each at V1, V2, V3, V4, V5, V7, V9 and V10.
3. **Optional (12 balls).** Shoot V8, a V1 repeat (V1R), and do the turret zero check.

**What the results mean:**

| What you see | Likely cause | Next step |
|---|---|---|
| Mostly hits at the new spots, pose ≥ waypoint at WP1/WP3 | The approach works | Do the proper calibration and validation (operator guide). |
| Shorts or longs clustered at certain distances | The speed curve | Calibration stations at those distances fix this. |
| Lateral misses, or V1 vs V2 (or V3 vs V4) scoring differently | Aim geometry: cell position, pivot offset, heading or turret zero | Check these before calibrating speeds. |

The screen shows each criterion. *model_usable* always fails for this model by design, because its coverage is incomplete; "Preliminary result" leaves it out.

Send `experiment.csv` back afterwards. It has the pose, distance, speed and turret angle for every volley, with per-ball outcomes.
