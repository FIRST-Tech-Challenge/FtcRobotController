# Turret auto-aim and shoot-on-the-move: setup and test guide

This package aims the turret at the goal using the goBILDA Pinpoint odometry, picks the flywheel
speed and hood angle for the distance, compensates for the robot driving and turning
("shoot on the move"), and only lets a ball into the flywheel when it is predicted to score.

**Use all 11 files together.** Files from earlier versions will not compile with these.

## 1. Files

| File | What it does |
|---|---|
| `AimConfig.java` | **Every robot number lives here.** Lines marked `>>> MEASURE <<<` still need real values. |
| `AutoAimTeleOp.java` | The TeleOp to drive and shoot with ("Auto Aim TeleOp"). |
| `AimTuner.java` | Calibration OpMode ("Aim Tuner"): moves the turret, hood and flywheel by hand and prints the numbers. |
| `AutoAim.java` | Connects everything and decides when a shot is good (`readyToFire()`). |
| `ShotSolver.java` | Shoot-on-the-move math: where to aim so the ball's drift carries it into the goal. |
| `ShotModel.java` | Ball-flight math: flywheel rpm, hood angle, flight time and predicted miss. |
| `Turret.java` | Turret motor control (feedforward + PID) with soft limits. |
| `Shooter.java` | Flywheel speed control and hood servo. |
| `Feeder.java` | Transfer motor, gate servo and BackTransfer servo. |
| `PinpointLocalizer.java` | Reads position, velocity and turn rate from the Pinpoint. |
| `README.md` | This guide. |

## 2. Install
1. Copy the 9 `.java` files into
   `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/aim/` (create the `aim` folder).
   The package line at the top of each file is `org.firstinspires.ftc.teamcode.aim`.
2. Needs FTC SDK 10.2 or newer (it uses the SDK's built-in `GoBildaPinpointDriver`). If the build
   says `getVelX(DistanceUnit)` doesn't exist, your SDK's Pinpoint driver is older: update the SDK.
3. Build and deploy. Two new OpModes appear in the TeleOp list, in group "aim".

## 3. Robot configuration names
These must match the Driver Hub configuration exactly, or the OpMode crashes on INIT with
"unable to find a hardware device". Change either the config or these strings.

| Device | Name the code expects | Where to change it |
|---|---|---|
| Turret motor | `Turret` | `AimConfig.TURRET_MOTOR` |
| Flywheel motor | `Shooter` | `AimConfig.FLYWHEEL_MOTOR` |
| Hood servo | `Hood` | `AimConfig.HOOD_SERVO` |
| Pinpoint | `pinpoint` | `AimConfig.PINPOINT` |
| Drive motors | `LF`, `RF`, `LB`, `RB` | top of `AutoAimTeleOp.runOpMode()` |
| Transfer motor | `Transfer` | `AimConfig.TRANSFER_MOTOR` |
| Gate servo | `Gate` | `AimConfig.GATE_SERVO` |
| BackTransfer servo | `BackTransfer` | `AimConfig.BACK_TRANSFER_SERVO` |

## 4. Code you must fill in before testing
- **Pinpoint setup** in `PinpointLocalizer.configure()`: pod offsets, pod type and encoder
  directions. If the team already has these in another OpMode, copy them in. Without them the
  position is wrong and nothing aims.
- **Feeder positions** in `AimConfig`: `GATE_CLOSED`, `GATE_OPEN`, `BACK_TRANSFER_HOLD`, `BACK_TRANSFER_FIRE`. Find them with Aim Tuner (gamepad 2 dpad). `Feeder.java` runs the transfer while the trigger is held and opens the gate (moving BackTransfer with it) only when the shot is ready.
- **Drive code** in `AutoAimTeleOp`: a basic field-centric mecanum drive is included. Check the motor
  directions, or replace it with the team's own drive code.

## 5. Values already set (from the robot as built)
| Thing | Value |
|---|---|
| Turret gearing | 60 T motor gear → 153 T turret gear (2.55 : 1) |
| Turret motor | 384.5 ticks/rev assumed (goBILDA 435 rpm). **Check the motor model**: someone said "453 rpm", and goBILDA has no such motor. |
| Turret center | 1.47 in behind and 0.138 in left of the robot center |
| Flywheel | 72 mm rhino wheel, 1:1 on a 6000 rpm bare motor (28 ticks/rev) |
| Flywheel axle | 11.19 in above the floor, 54 mm (2.126 in) in front of the turret center |
| Hood | adjustable, with a 28 mm counter roller at 2× flywheel rpm |

Two assumptions to check by looking at the shooter:
- The ball passes **over** the flywheel with the hood above it. If the flywheel is above the ball,
  set `BALL_ABOVE_FLYWHEEL = false`.
- The counter roller's surface moves **the same way as the ball** (it spins opposite the
  flywheel). If not, the exit-speed formula in `ShotModel.exitPerSurface()` is wrong.

The turret center offset must be measured from the point the Pinpoint reports as the robot's
position (the point its pod offsets were measured from).

## 6. Tests, in order
Do them in this order: each test depends on the ones before it. Use **Aim Tuner** for tests 1–5.
**Before every run, line the turret up on its zero mark.** The turret encoder reads 0 wherever the
turret is when the OpMode starts; `TURRET_START_DEG` is the angle of that mark (0 = shooter
pointing straight out the front of the robot).

### Test 1: Pinpoint (robot on the floor, shooter off)
1. Run Aim Tuner. Push the robot straight forward 24 in. **Pass:** Pose x goes up by about 24
   and y stays near 0.
2. Push it 24 in to its left. **Pass:** y goes up by about 24.
3. Turn it 90° counter-clockwise (seen from above). **Pass:** heading goes up by about 90.
4. Turn it 90° and push it forward again while watching Velocity. If vx/vy follow the field
   (not the robot), keep `PINPOINT_VEL_IS_FIELD_FRAME = true`; otherwise set it to false.
If 1–3 fail, fix the Pinpoint setup (section 4) before going on.

### Test 2: Turret direction, scale and limits (flywheel off)
1. Push the right stick right a little. **Pass:** the turret turns counter-clockwise (seen from
   above) and Turret angle goes **up**. If it turns the wrong way, flip `TURRET_MOTOR_REVERSED`.
2. Mark the turret, then jog it exactly one full turn by hand control. **Pass:** the angle changes by
   360° ± 3°. If it doesn't, the motor's ticks/rev (`TURRET_TICKS_PER_MOTOR_REV`) or the
   gear ratio is wrong.
3. Jog slowly to each end of the cable chain's safe travel and note the angle. Set
   `TURRET_MIN_DEG` / `TURRET_MAX_DEG` about 10° inside those. **Pass:** the turret stops by
   itself at the limits.

### Test 3: Hood calibration (flywheel off at first)
1. Press dpad up/down in small steps. **Find the servo positions where the hood hits its
   physical ends** and stay at least 0.03 inside them.
2. The code needs the **launch angle** (the direction the ball leaves, above horizontal), not the
   hood plate's angle. Spin the flywheel to about 2000 rpm, shoot one ball at a servo position near
   each end, and film from the side (a phone at 240 fps is ideal). Measure the angle of the ball's
   first few inches of flight.
3. Enter those two points as `HOOD_SERVO_A` / `HOOD_ANGLE_A_DEG` and `HOOD_SERVO_B` /
   `HOOD_ANGLE_B_DEG`. Set `HOOD_MIN_DEG` / `HOOD_MAX_DEG` to the angles at your safe servo limits.
4. **Pass:** at a middle servo position, the filmed angle matches "Hood angle the code would
   assume" within about 2°.

### Test 4: Flywheel speed control
1. Dpad right to 2000 rpm. **Pass:** measured rpm settles within about 30 rpm of target in
   under 1 s and holds there.
   - Settles below the target: raise `FLYWHEEL_KV` a little (try 1.1 × the current value).
   - Overshoots or oscillates: lower `FLYWHEEL_KP`.
   - Measured rpm reads negative or zero: flip `FLYWHEEL_REVERSED` or check the encoder cable.
2. Repeat at 1500 and 2500 rpm (about the range shots need).

### Test 5: Exit-speed calibration and rpm sag
1. At 2000 rpm, film one shot from the side at 240 fps with a ruler or known distance in view.
   Measure the ball's speed over its first few frames (distance ÷ time). Divide by the
   "Predicted exit speed" shown and multiply `EXIT_SPEED_EFFICIENCY` (starts at 0.85) by that ratio.
2. Feed 4 balls quickly (right trigger) and read "Lowest rpm while feeding" (A resets it).
   Write down how far the wheel drops per ball and how long it takes to recover. The code can
   absorb about a 10 % drop at normal distances, so if it drops more, the gate will wait for
   recovery.

### Test 6: Goal position
Put the goal's x, y and z (center of the opening, in inches) and the robot's starting pose into the
top of `AutoAimTeleOp`, **in the same field coordinates the Pinpoint uses**. Also set
`GOAL_OPENING_WIDTH_IN`, `GOAL_OPENING_HEIGHT_IN` and `GOAL_OPENING_TILT_DEG` in `AimConfig`. `GOAL_Z` is the height of the opening's center.

From here on use **Auto Aim TeleOp**. Choose the alliance during INIT (X = blue, B = red).

### Test 7: Turret tracking (robot standing still, then turning)
1. Start the TeleOp with the robot still. **Pass:** the turret swings to point at the goal and
   "turret err" is under 1°.
2. Drive in a circle around the goal and spin the robot in place. **Pass:** the turret stays on
   the goal and "turret err" stays under about 2°.
   - Lags behind while the robot turns: raise `TURRET_KV`.
   - Leads (gets ahead): lower `TURRET_KV`.
   - Oscillates when stopped: lower `TURRET_KP` or raise `TURRET_KD` a little.
   - Creeps or stalls just short: raise `TURRET_KS`.

### Test 8: Standing shots and distance tuning
1. Shoot from about 3 distances (for example 40, 80 and 120 in), standing still.
2. If one distance is consistently long or short, change its entry in `SPEED_BIAS_TABLE`:
   short → raise its value by 0.02 at a time, long → lower it. Add rows for more distances.
3. **Pass:** standing shots score from everywhere you plan to shoot.

### Test 9: Shooting on the move
1. Drive slowly past the goal sideways while holding the trigger. Then drive toward it and away
   from it.
2. Balls miss behind the direction of travel → raise `SOTM_GAIN` (max about 1.1) or
   `AIM_LOOKAHEAD_S`. Balls miss ahead → lower them. Telemetry "v along / across goal line"
   shows the speed being compensated.
3. Then try turning while driving. **Pass:** most shots score at normal driving speed.

### Test 10: Rapid fire
Hold the trigger with 4 balls loaded. The gate should open only when "READY" is true, so balls
leave as fast as the flywheel recovers. If the gate waits a long time between balls, check the
"miss range" line: if it shows short, the wheel hasn't recovered yet. Lower
`FLYWHEEL_BOOST_BAND_RPM` (for example to 80) so full power kicks in sooner, or add flywheel mass.

## 7. Reading the TeleOp telemetry
| Line | Meaning |
|---|---|
| pose / robot vel | Pinpoint position, speed and turn rate |
| v along / across goal line | robot speed toward the goal (+) and sideways |
| dist real / virtual | distance to the goal, and to the shifted "virtual goal" actually aimed at |
| turret tgt / now / err | where the turret should point, where it is, and the difference |
| flywheel tgt / now | flywheel target and measured rpm |
| exit speed / backspin | predicted ball speed and spin at the measured rpm |
| release height | where the ball's center leaves the shooter (12–13.5 in) |
| launch / entry / tof | hood launch angle, how steeply the ball comes down, flight time |
| miss range / lateral | predicted miss if fired right now, and the allowed miss (±) |
| READY | true when a ball fired now is predicted to score |

## 8. If something goes wrong
- **Turret spins away and hits a limit:** motor direction is flipped (test 2.1).
- **Turret aims at the wrong place:** Pinpoint setup, start pose, or goal coordinates use
  different field coordinates; or the turret wasn't on its zero mark at start.
- **READY never turns true:** check "miss range" and "miss lateral". Large range miss → exit speed or
  hood calibration is off (tests 3 and 5) or the goal opening size or tilt in `AimConfig` is wrong. "AT LIMIT"
  → the goal is outside the turret's range.
- **Close shots never fire:** up close the ideal steep arc needs more hood angle than the hood can
  reach. If the hood can physically go higher, raise `HOOD_MAX_DEG`.
- **Loop time over about 20 ms:** telemetry "loop" line. Close other apps on the Driver Hub and
  avoid extra I2C sensors in the loop.

## 9. How it works (short version)
- Once the ball leaves, it keeps the shooter's velocity, so it drifts by (shooter velocity × flight
  time). The code aims at `goal − shooter velocity × flight time` (the "virtual goal") and
  repeats the calculation a few times, because flight time depends on distance.
- The turret target is (direction to the goal − robot heading). Its feedforward speed is (rate the
  goal direction is turning − robot turn rate), so it turns against the robot's rotation before any
  error builds up.
- The flywheel spins to 12 % above the minimum speed for that distance, and the hood picks the
  steep arc. When the wheel slows after a shot, the hood re-aims for the speed the wheel actually
  has, and the gate only opens when the predicted landing point is inside the goal.

## 10. Calibrating on the field (Auto Aim TeleOp)
1. Stand still at a spot and shoot (hold **right bumper** with the right trigger to fire even if READY is false).
2. Nudge until shots go in: **dpad up/down** = flywheel speed ±1 % (short → up, long → down),
   **dpad left/right** = turret aim ±0.5° left/right. **A** resets the nudges.
3. Press **Y** to save. The nudges become a point in `SPEED_BIAS_TABLE` / `TURRET_TRIM_TABLE` at
   that distance ("dist" on the CALIBRATE line), the nudges go back to 0, and the aim stays the same.
   Between saved spots the code blends; beyond the nearest/farthest spot it uses that spot's values.
4. Repeat at 3–5 spots, close to far. **X** deletes the saved point nearest your distance.
5. Saved points live in `/sdcard/FIRST/aim_calibration.csv` and load every run. To make them
   permanent in the code, copy the `SPEED_BIAS_TABLE` / `TURRET_TRIM_TABLE` lines from telemetry
   into `AimConfig.java` (or `adb pull /sdcard/FIRST/aim_calibration.csv`). While
   `USE_SAVED_CALIBRATION = true` the file overrides those AimConfig tables.
