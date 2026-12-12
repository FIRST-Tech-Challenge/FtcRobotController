package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

// Non-final statics are live-tunable from Panels. Hardware names and motor
// directions are final: they're only applied when an OpMode initializes.
// All hardware names, ports, and directions are PM defaults: VERIFY ON ROBOT.
@Configurable
public final class RoboConstants {
    // ====== Drivetrain ======
    // goBILDA 5203 435 RPM. Left side on the Control Hub, right side on the Expansion Hub
    public static final String DRIVE_LEFT_FRONT_NAME  = "leftFront";   // CH M1
    public static final String DRIVE_LEFT_BACK_NAME   = "leftBack";    // CH M0
    public static final String DRIVE_RIGHT_FRONT_NAME = "rightFront";  // EH M1
    public static final String DRIVE_RIGHT_BACK_NAME  = "rightBack";   // EH M0
    public static final DcMotorSimple.Direction DRIVE_LEFT_FRONT_DIRECTION  = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction DRIVE_LEFT_BACK_DIRECTION   = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction DRIVE_RIGHT_FRONT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction DRIVE_RIGHT_BACK_DIRECTION  = DcMotorSimple.Direction.FORWARD;
    // Drive voltage compensation (2026-11-09: now TeleOp too, every loop). Same stick = same speed at any battery.
    // 12.5 = roughly a fresh battery under load, so the robot feels like it always did on a fresh battery.
    public static double  DRIVE_NOMINAL_VOLTAGE      = 12.5;
    public static boolean DRIVE_VOLTAGE_COMP_ENABLED = true;
    // Load shedding (2026-11-05): while SHOOTING and a flywheel side is recovering, drive power is scaled down to
    // this at the worst dip (FLYWHEEL_FEED_MIN_RPM). The drivetrain is the biggest current draw on the robot.
    // 1.0 = off (driver always gets full power). Try 0.7 if shots dip while driving and shooting at once.
    public static double DRIVE_SHOOT_MIN_SCALE = 1.0;

    // ===== Intake =====
    // Expansion Hub motor port 3, goBILDA 5203 1150 RPM
    public static final String INTAKE_MOTOR_NAME = "intake";
    public static final DcMotorSimple.Direction INTAKE_DIRECTION = DcMotorSimple.Direction.REVERSE; // flipped 2026-10-24: ran backward
    public static double INTAKE_POWER         = 1.0;
    public static double INTAKE_REVERSE_POWER = -1.0;
    // JoJa Tele: intake power while shooting (flywheel on + stopper open) without the left trigger.
    // Keeps balls moving up to the indexer. Used for ALL shooting, left trigger held or not. (2026-11-04: 0.5 -> 0.7)
    public static double INTAKE_SHOOT_POWER   = 1.0;
    // Proportional feed (2026-11-05): while a flywheel side recovers from a ball, the intake backs off toward this
    // (more battery for the flywheel). Feed scale 1 = INTAKE_SHOOT_POWER, 0 = this. See FLYWHEEL_FEED_FULL/MIN_RPM.
    public static double INTAKE_SHOOT_MIN_POWER = 0.4;

    // ===== Indexer =====
    // Control Hub motor port 3, goBILDA 5203 3.7:1 (~1620 RPM). Swapped from 1150 RPM 2026-11-04
    public static final String INDEXER_MOTOR_NAME = "indexer";
    public static final DcMotorSimple.Direction INDEXER_DIRECTION = DcMotorSimple.Direction.REVERSE; // flipped 2026-10-24: ran backward
    // 2026-11-04: both raised to full speed (were intake 0.6, feed 0.8). 1.0 is the motor's max.
    public static double INDEXER_INTAKE_POWER  = 0.5;   // 2026-11-04: halved (was 1.0) at team request

    public static double INDEXER_FEED_POWER = 0.9;   // 2026-11-11: 90% (was 1.0) at team request
    // 2026-11-04 (3.7:1 motor): the feed gate used to STOP the indexer between balls, so it restarted from a dead
    // stop every ball. Each restart pulls a big current spike (brownout) and wastes time (slow balls per second).
    // Now, while the flywheel recovers, the indexer just slows to this power instead of stopping.
    // Balls/sec still slow? Raise it. Flywheel dips deeper? Lower it. 0 = stop like before.
    public static double INDEXER_FEED_SLOW_POWER = 0.35;
    // How fast the indexer power may RISE, in power per second (5 = 0 to full in 0.2 s). Cuts the start-up current
    // spike that browns out the hub. Slowing down / stopping is always instant. Still browning out? Lower it.
    public static double INDEXER_RAMP_PER_SEC = 20.0; // 2026-11-05: 5 -> 20 (0 to full in 0.05 s) for max feed speed. Brownouts? Back to 5.
    public static double INDEXER_FEED_VOLTS    = 12.0;   // shooting: ~6 V to the motor, any battery level (raised from 5 V, 2026-10-24)
    public static double INDEXER_REVERSE_POWER = -1.0;

    // ----- Indexer target RPM (2026-11-17) -----
    // ENCODER WIRING (2026-12-09 rebuild): the indexer's encoder cable is in CONTROL HUB encoder port 3, the same
    // number as its motor port (CH M3), so it's read through the indexer motor itself. (EXPANSION HUB encoder port 3
    // is now the intake motor's own encoder; nothing reads it yet.) If the cable ever moves, change this to match:
    // an encoder port is read through the motor on the port with the same number.
    public static final String INDEXER_ENCODER_MOTOR_NAME = INDEXER_MOTOR_NAME;
    // 5203 motor with a 3.7:1 gearbox (~1621.6 RPM): 28 counts per motor turn x 3.7 = 103.6 counts per output turn
    public static double INDEXER_TPR = 28.0 * 3.7;
    public static double INDEXER_GEAR_RATIO = 1.0;          // motor turns per roller turn (1 = roller on the motor)
    // true = hold these RPMs (feedforward + P, battery compensated). false = the old fixed powers above.
    public static boolean INDEXER_VELOCITY_ENABLED = true;
    // 2026-12-11: shooting feed is a steady 500 RPM (tele + auto), so balls 3-4 don't hit a wheel still recovering.
    // Keep FEED_SLOW at or below FEED, or the indexer speeds UP during a dip. Max is ~1290 RPM at 12 V.
    public static double INDEXER_FEED_RPM      = 500.0;    // shooting
    public static double INDEXER_INTAKE_RPM    = 4000.0;    // intaking
    public static double INDEXER_FEED_SLOW_RPM = 500.0;    // shooting while the flywheel recovers (proportional feed)
    // Control: power = kS + kV * targetRPM + kP * (targetRPM - RPM)   (at 12 V, scaled for the battery)
    public static double INDEXER_kS = 0.0849;      // powecqqqqqqqo start turning
    public static double INDEXER_kV = 0.0007098;  // power per RPM (1 / 1620: full power ~ full speed)
    public static double INDEXER_kP = 0.00035;     // extra power per RPM too slow (100 RPM slow = +0.2 power)
    public static double INDEXER_NOMINAL_VOLTAGE = 12.0;
    // 2026-11-20: balls stacked against the CLOSED stopper slow the roller, and the RPM control then pushed up to
    // full power: enough to force the stopper open (Flower intaking). So while INTAKING:
    //   - power is never more than INDEXER_INTAKE_MAX_POWER
    //   - roller below INDEXER_JAM_RPM for INDEXER_JAM_S = balls are against the stopper (full): only
    //     INDEXER_HOLD_POWER (holds the balls, doesn't shove them) until the indexer gets another state
    // Stopper still pushed open? lower INDEXER_HOLD_POWER / INDEXER_INTAKE_MAX_POWER. Balls not going in? raise them.
    public static double INDEXER_INTAKE_MAX_POWER = 0.75;
    public static double INDEXER_JAM_RPM  = 300.0;
    public static double INDEXER_JAM_S    = 0.15;
    public static double INDEXER_HOLD_POWER = 0.2;

    // ===== Stopper =====
    // Control Hub servo port 0, goBILDA positional servo
    public static final String STOPPER_SERVO_NAME = "stopper";
    // Servo positions are absolute angles: 0.0 and 1.0 are the two ends of its 300 deg travel. Never negative.
    public static final Servo.Direction STOPPER_DIRECTION = Servo.Direction.FORWARD;
    // goBILDA speed servo: 0.0-1.0 spans ~270 deg on the SDK's default 600-2400us signal, so 90 deg = 0.333
    public static double STOPPER_CLOSED_POS = 1.00;  // intaking / holding balls (set by team 2026-10-24)
    public static double STOPPER_OPEN_POS   = 0.79;  // shooting (set by team 2026-10-24)
    // How long the stopper takes to swing fully open (0.25 -> 0.05 = ~54 deg on a speed servo). The indexer +
    // intake start only after this (2026-11-17). First ball still clips the stopper? Raise it. Feels slow? Lower it.
    public static double STOPPER_OPEN_TIME_S = 0.25;

    // ====== Flywheel ======
    // 2x goBILDA 5203 bare motor (6000 RPM), same power to both
    public static final String FLYWHEEL_LEFT_MOTOR_NAME = "flywheelLeft";   // CH M2
    public static final String FLYWHEEL_RIGHT_MOTOR_NAME = "flywheelRight";  // EH M2
    // One motor on each side of the shooter, mirrored, so one is reversed to spin the wheel the same way. VERIFY
    public static final DcMotorSimple.Direction FLYWHEEL_LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction FLYWHEEL_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final int FLYWHEEL_TPR = 28;            // bare motor encoder, ticks per motor rev
    public static double FLYWHEEL_GEAR_RATIO    = 1.0;    // motor revs per wheel rev. JoJa: 1:1
    public static double FLYWHEEL_TARGET_RPM    = 2680; // wheel RPM (set by team 2026-10-24)
    // ===== JoJa Tele: target RPM by distance to the target point (2026-11-18) =====
    // Distance = robot to the target the aim picks (target 1 or 2 by robot x, see AIM_). The RPM is a straight line
    // between the 4 points below (closer than point 1 = point 1's RPM, farther than point 4 = point 4's RPM).
    // D-pad up / down adds +/-100 on top. false = the plain FLYWHEEL_TARGET_RPM (+ D-pad) like before.
    // TO TUNE: drive to a spot, read "Distance to target" on the Driver Hub, use D-pad until it scores, then write
    // that distance + RPM into one point. Distances must go up from 1 to 4. ALL 4 START AT 3255 = no change yet.
    public static boolean RPM_BY_DISTANCE = true;
    // Panels graph zoom (JoJa Tele graph()): the y-axis shows TARGET +/- this many RPM. Anything outside is drawn
    // flat on the edge. Bigger = see more, smaller = see small wiggles. Live-tunable in Panels.
    public static double GRAPH_RPM_WINDOW = 75.0; // 2026-11-04: was 150, zoomed in more
    public static double FLYWHEEL_RPM_TOLERANCE = 200.0; // tuned 2026-10-24:
    // wide so the stopper opens reliably
    // 2026-10-29: zone was 300. A side that settled >300 below target never built any integral, so kI did nothing.
    public static double FLYWHEEL_I_ZONE_RPM = 1000.0; // integral only builds within this many RPM of target (held, not reset, outside)
    public static double FLYWHEEL_I_MAX_POWER = 0.8;   // the integral can add/remove at most this much power (anti-windup)
    public static double FLYWHEEL_NOMINAL_VOLTAGE = 12.0; // flywheel power is scaled by this / battery voltage (voltage compensation)
    // Fast spin-up (boost): full power until a side is within BOOST_BAND of target, then PIDF takes over.
    // Boost only happens once per spin-up. 2026-11-02: re-entering boost (500 RPM below) made a full-power /
    // too-little-power cycle that swung 2300-3100 RPM, so after spin-up the PIDF alone holds the speed.
    // Overshoots past target? Raise BOOST_BAND. Still slow near the end? Lower it.
    public static double FLYWHEEL_BOOST_BAND_RPM = 200.0;
    // Shot recovery (only while the stopper is open): full power whenever a side is more than this below target.
    // Small = fights every dip right away. If it overshoots above target while shooting, raise it a little.
    public static double FLYWHEEL_RECOVERY_BAND_RPM = 30.0;
    // Overshoot fix (2026-12-11): the measured speed is late, so full power stayed on after the wheel was really back,
    // and balls 2 and 3 hit a wheel ABOVE target. Now the speed gained during the last DELAY_S (worked out from the
    // power sent and kA) is counted too, so full power ends on time. Only used for shot recovery, not for the PID.
    // Still overshoots while shooting? raise it (0.05, 0.06). Comes back too slowly / stays low? lower it. 0 = off.
    public static double FLYWHEEL_RECOVERY_DELAY_S = 0.04;
    // ===== Auto shoot (JoJa Tele, 2026-11-09, subsystems/AutoShoot) =====
    // Hold RT: once BOTH sides are within READY_RPM of target for READY_S, the stopper opens by itself.
    // Each ball shows up as a dip of more than HIT_RPM. The stopper closes by itself once no new dip for EMPTY_S
    // (balls gone), or no ball at all within NO_BALL_S, or after MAX_S. Once per RT press. R1 still works (cancels auto).
    public static boolean AUTO_SHOOT_ENABLED  = true;
    public static double AUTO_SHOOT_READY_RPM = 80;  // opens too late / never? raise it. First shot weak? lower it.
    public static double AUTO_SHOOT_READY_S   = 0.15;  // must stay at speed this long (not just touch the target)
    public static double AUTO_SHOOT_HIT_RPM   = 60.0;  // dip size that counts as a ball. Missed balls? lower it.
    public static double AUTO_SHOOT_EMPTY_S   = 0.6;   // closes too early mid-volley? raise it. Stays open too long? lower it.
    public static double AUTO_SHOOT_NO_BALL_S = 1.0;
    public static double AUTO_SHOOT_MAX_S     = 4.0;
    // Autonomous (JoJaPedroAuto, 2026-11-13). "Shoot" uses the auto shoot above (also when AUTO_SHOOT_ENABLED is off).
    public static double AUTO_SHOOT_STEP_MAX_S = 5.0; // never stay at a shoot spot longer than this (e.g. never reaches RPM)
    public static double AUTO_COLLECT_DWELL_S  = 0.75; // "Garden": keep intaking this long after arriving
    public static double AUTO_FLOWER_EARLY_S   = 0.3;  // "Flower": match loader down + intake this long BEFORE arriving
    public static double AUTO_FLOWER_WAIT_S    = 3.0;  // "Flower" / "Matchloader-down": stay there this long, intaking (2026-11-13: 4 -> 3)
    public static double AUTO_LOADER_MOVE_S    = 0.6;  // "Matchloader-down": wait for the servo to get ALL the way down before driving (2026-11-14: 0.3 -> 0.6)
    // ===== Path end (all autos, 2026-11-20): stop the oscillating at the end of a path =====
    // A path is done once the robot is within AUTO_END_TOL_IN and AUTO_END_TOL_DEG of its end point. Then the
    // robot STOPS (brakes) instead of fighting for the exact spot, so it doesn't wobble while it shoots / intakes.
    // Not within that AUTO_ALIGN_MAX_S after reaching the end, or stuck (moved < 0.5 in for AUTO_ALIGN_MAX_S)
    // = give up and do the next step anyway.
    //   Still wobbles? raise the tolerances. Stops too far from the spot? lower them.
    public static double AUTO_END_TOL_IN  = 1.5;   // inches from the end point
    public static double AUTO_END_TOL_DEG = 4.0;   // degrees from the end heading
    public static double AUTO_ALIGN_MAX_S = 3.0;   // longest it tries to line up before going on
    // 2tips-DOWN2 only (2026-11-20, to fit in 30 s). The other autos keep the values above.
    //   Balls not all in at a stop? raise AUTO2_INTAKE_WAIT_S. Last ball of a volley left in? raise AUTO2_SHOOT_EMPTY_S.
    public static double AUTO2_INTAKE_WAIT_S  = 2.0;  // Garden intake / match loader stops (others: AUTO_FLOWER_WAIT_S 3 s)
    public static double AUTO2_SHOOT_EMPTY_S  = 0.6;  // auto shoot "empty" time (2026-12-11: 0.4 -> 0.6, the 500 RPM feed spaces balls out more)
    public static double AUTO_LOADER_UP_SLOW_S = 1.5;  // LOADER_UP_SLOW: match loader goes UP slowly over this long while driving (no auto uses it since Punahou was deleted 2026-11-20)
    // MASTER SWITCH (2026-11-05): false = NO feed gate. Indexer + intake feed at full speed the whole time the stopper
    // is open, no waiting for spin-up, no slowing during dips (like before the gate existed). Fastest balls/sec.
    // true = everything below (spin-up wait + proportional feed). Live-tunable in Panels.
    public static boolean FLYWHEEL_FEED_GATE_ENABLED = true; // 2026-12-02: on, so every ball hits the same wheel speed
    // Feed gate (2026-11-03): a POLLEN hitting both wheels took them to ~2800, and the next ball came in before they
    // recovered. Now the indexer PAUSES while either side is more than FEED_PAUSE below target, and feeds again once
    // both are back within FEED_RESUME. Each ball leaves at ~target speed, and the dips can't stack up.
    // Shooting too slow (long pauses)? Raise FEED_PAUSE. Still dipping deep? Lower it.
    public static double FLYWHEEL_FEED_PAUSE_RPM  = 100.0;
    public static double FLYWHEEL_FEED_RESUME_RPM = 40.0;
    // 2026-11-04: the pause could lock up: a POLLEN already touching the wheel was held there by the braked indexer,
    // so the wheel never sped back up and the indexer never restarted (flywheel stalled). Now a pause lasts at most
    // this long; then the indexer feeds anyway (pushes the ball through) until both sides are back near target.
    public static double FLYWHEEL_FEED_MAX_PAUSE_S = 0.25;
    // Proportional feed (2026-11-05): instead of full / slow, the indexer + intake slow down IN PROPORTION to the dip:
    //   worst side within FEED_FULL_RPM of target -> full feed (INDEXER_FEED_POWER / INTAKE_SHOOT_POWER)
    //   worst side FEED_MIN_RPM or more below     -> minimum feed (INDEXER_FEED_SLOW_POWER / INTAKE_SHOOT_MIN_POWER)
    //   in between                                -> in between
    // Faster balls/sec: raise FEED_FULL (feeds at full through small dips). Steadier RPM: lower it.
    public static double FLYWHEEL_FEED_FULL_RPM = 50.0;
    public static double FLYWHEEL_FEED_MIN_RPM  = 200.0;
    // The two flywheel motors are NOT mechanically connected, so each side has its own loop and gains.
    // 2026-11-05 rework (see Flywheel.java): rotational feedforward kS + kV*target does almost all the work,
    // then feedback: kP*error + kI*integral + kD*(-accel) + kA*(slowing rate). Error in wheel RPM, accel in RPM/s.
    // kD now acts on the measured speed (not the error), so it damps without kicking. 0 = off.
    // 2026-10-29: old kP/kI (0.001 / 0.0005) oscillated +/-300 RPM. kV does most of the work (~0.58 power at 3400),
    // kP only fixes what kV misses, kI slowly removes the leftover (friction) error.
    // If it still oscillates: lower kP. If it settles below target too slowly: raise kI a little.
    // 2026-11-02: kP 0.00015 / kI 0.0003 were too weak to hold the speed (it sagged ~500 RPM). Doubled both.
    // Shaking fast around target (+/-100 every few tenths of a second)? Lower kP. Slow drift below target? Raise kI.
    public static double FLYWHEEL_LEFT_kP  = 0.0003626;  // SysId 2026-11-05
    public static double FLYWHEEL_LEFT_kI  = 0.0017002;  // SysId 2026-11-05
    public static double FLYWHEEL_LEFT_kD  = 0.0000125;  // SysId 2026-11-05
    public static double FLYWHEEL_LEFT_kV  = 0.0001718;  // SysId 2026-11-05
    public static double FLYWHEEL_LEFT_kS  = 0.1685;  // SysId 2026-11-05
    public static double FLYWHEEL_LEFT_kA  = 0.0000620;  // SysId 2026-11-05
    // 2026-12-11: squared term of the feedforward (power per RPM^2): ff = kS + kV*rpm + kQ*rpm^2. From JoJa Flywheel
    // SysId (quadratic fit). 0 = the old straight line. Copy kS, kV AND kQ together: they belong to the same fit.
    public static double FLYWHEEL_LEFT_kQ  = 0;

    public static double FLYWHEEL_RIGHT_kP = 0.0002779;  // SysId 2026-11-05
    public static double FLYWHEEL_RIGHT_kI = 0.0020726;  // SysId 2026-11-05
    public static double FLYWHEEL_RIGHT_kD = 0.0001000;  // SysId 2026-11-05
    public static double FLYWHEEL_RIGHT_kV = 0.0001782;  // SysId 2026-11-05
    public static double FLYWHEEL_RIGHT_kS = 0.1150;  // SysId 2026-11-05
    public static double FLYWHEEL_RIGHT_kA = 0.0000547;  // SysId 2026-11-05
    public static double FLYWHEEL_RIGHT_kQ = 0.0000000;

    // Smoothing for the measured acceleration, in SECONDS (2026-11-05: was a per-loop 0.3, which changed with the
    // loop speed). Encoder velocity is noisy; this filters out the noise. Bigger = smoother but reacts later.
    // kA / kD power jittery at steady speed? Raise it (0.05). Want faster reaction to hits? Lower it (0.02).
    public static double FLYWHEEL_ACCEL_FILTER_S = 0.03;

    // ===== Match Loader =====
    // Expansion Hub servo port 0, goBILDA positional servo7i
    public static final String MATCH_LOADER_SERVO_NAME = "matchLoader";   // RIGHT match loader, EH servo 0 (the original one)
    // 2026-12-09: second (LEFT) match loader, CH servo 2. Only JoJa Match Loader Test uses it so far: Tele / autos
    // still move only the right one until its UP / MIDDLE / DOWN positions are measured.
    public static final String MATCH_LOADER_LEFT_SERVO_NAME = "leftMatchLoader";
    public static double MATCH_LOADER_DOWN_POS = 0.38; // deployed down (JoJa Match Loader Test, 2026-11-09)
    public static double MATCH_LOADER_UP_POS   = 0.74; // closed / up (JoJa Match Loader Test, 2026-11-09)
    public static double MATCH_LOADER_MIDDLE_POS = 0.524; // pollen-only gap, no nectar (JoJa Match Loader Test, 2026-11-09)
    // Trim added to ALL three positions (fixes a servo horn screwed on at the wrong angle).
    // Adjust live in JoJa Tele with the D-pad, then copy the value shown on the Driver Hub here.
    public static double MATCH_LOADER_OFFSET = 0.0;

    // ===== Odometry (goBILDA Pinpoint + 2 pods) =====
    // Control Hub I2C bus 1. Driver Hub config: "goBILDA Pinpoint Odometry Computer" named "pinpoint"
    public static final String PINPOINT_NAME = "pinpoint";
    public static boolean PINPOINT_4_BAR_POD = true;  // true = 4-Bar Odometry Pod, false = Swingarm Pod (Pedro AutoTune 2026-11-10)
    // ONE place for the Pinpoint settings: Pedro (pedro/Constants), JoJa Tele and JoJa Odometry Test all read these.
    // Tune with Pedro AutoTune > Pinpoint Procedure (see pedro/Tuning.java), then copy its Java tab values HERE:
    //   xPodOffset -> PINPOINT_X_OFFSET_IN, yPodOffset -> PINPOINT_Y_OFFSET_IN,
    //   xPodDirection / yPodDirection REVERSED -> PINPOINT_X_REVERSED / PINPOINT_Y_REVERSED = true, podType -> PINPOINT_4_BAR_POD
    // Offsets from the robot center, inches (Pedro AutoTune > Pinpoint Procedure, 2026-11-10):
    // X offset = how far LEFT (+) / right (-) the FORWARD pod (X port) is. Y offset = how far FORWARD (+) / back (-) the STRAFE pod (Y port) is.
    // Average of 2 counterclockwise runs: X 1.811 / 1.522, Y -5.371 / -3.218 (Y runs 2.2 in apart: redo if Loc Test 3 drifts)
    public static double PINPOINT_X_OFFSET_IN = 1.666;
    public static double PINPOINT_Y_OFFSET_IN = -4.294; // the strafe pod is ~4.3 in BEHIND the center
    // Push robot forward: X should go UP. Push left: Y should go UP. If not, flip it (JoJa Odometry Test D-pad L/R).
    // Pedro AutoTune 2026-11-10: xPodDirection FORWARD, yPodDirection REVERSED. 2026-11-11: X was flipped to true
    // by hand and every Loc Test / R1 broke (forward read as backward). Only change these after AutoTune says so.
    public static boolean PINPOINT_X_REVERSED = false;
    public static boolean PINPOINT_Y_REVERSED = true;

    // ===== JoJa Tele A button: "the robot is HERE" (2026-11-11) =====
    // A sets x = A_X, y = A_Y AND heading = A_HEADING_DEG (also the pose at Init).
    // Heading = the way the robot's FRONT faces on the Pedro field:
    //   0 = right (+X)   90 = up the field (+Y)   180 = left (-X)   -90 = down (-Y)
    // Wrong heading = the whole map is turned: driving into the field gives NEGATIVE x / y. Never fix that by
    // reversing a pod (that breaks Pedro): fix this heading.
    public static double A_X = 0.0;
    public static double A_Y = 0.0;
    public static double A_HEADING_DEG = 0.0;

    // ===== JoJa Tele A / B: aim at a target point (2026-11-18, replaces the hive aim; was R1) =====
    // heading theta = atan2(target y - robot y, target x - robot x)   (inverse tangent, all 4 quadrants)
    // Coordinates are the SAME map the Driver Hub "Odometry/X, Y" shows (A = A_X, A_Y, A_HEADING_DEG).
    // Which target, by the robot's x:
    //   x > AIM_TARGET1_ZONE_X (-50) -> target 1      x < AIM_TARGET2_ZONE_X (-70) -> target 2
    //   in between: keeps the target it already had (no flip-flopping); just turned on in between = the nearer one
    // (Team notes: target 1 heading 0 deg, target 2 heading 180 deg; not used by the code, atan2 sets the angle.)
    // 2026-11-20: auto heading = A or B (M1 / M2 paddles), zeroing = Y. Buttons are in JoJaTeleOp.
    public static double AIM_TARGET1_ZONE_X = 50.0;
    public static double AIM_TARGET2_ZONE_X = 70.0;
    public static double AIM_TARGET1_X = 47.5;
    public static double AIM_TARGET1_Y = -53.75;
    public static double AIM_TARGET2_X = 75.0;
    public static double AIM_TARGET2_Y = -53.75;
    // The shooter is on the back: true = the robot's BACK points at the target (front heading = theta + 180).
    // Robot aims exactly the wrong way round? flip this.
    public static boolean AIM_SHOOTER_ON_BACK = true;
    public static double AIM_KP = 1.0;             // turn power per radian of error. Overshoots / wobbles? lower it
    public static double AIM_KD = 0.08;            // brake: turn power per rad/s of turning. Overshoots? raise it
    public static double AIM_MAX_TURN = 0.5;       // fastest turn power while aiming
    public static double AIM_MIN_TURN = 0.07;      // smallest turn power (stops just short? raise it. Buzzes? lower it)
    public static double AIM_TOLERANCE_DEG = 1.5;  // this close = AIMED, stop turning
    public static double AIM_CANCEL_STICK = 0.2;   // right stick moved more than this = you take over turning

    // ====== Turret (rewritten 2026-12-09, JoJa Tele: subsystems/Turret. Also JoJa Turret Test) ======
    // REV Smart Robot Servo, CONTINUOUS mode (config type: Continuous Rotation Servo), Expansion Hub servo port 5, 1:1 to the turret
    public static final String TURRET_SERVO_NAME = "turret";
    // REV Through Bore (A/B) on the turret, in CONTROL HUB encoder port 1 (2026-12-09, was 3): READ through the motor on
    // CH M1 = "leftFront" (the drive motors have no encoders of their own; the code never reads them)
    public static final String TURRET_ENCODER_MOTOR_NAME = DRIVE_LEFT_FRONT_NAME;
    public static double TURRET_TICKS_PER_REV   = 8192.0; // REV Through Bore
    // + angle = left (counterclockwise from above). Check with JoJa Turret Test.
    public static double TURRET_ENCODER_SIGN = 1.0;       // 1 or -1
    public static double TURRET_SERVO_SIGN   = 1.0;       // 1 or -1
    // JoJa Tele (2026-12-10): the turret is at TURRET_TELE_START_DEG when Tele starts (where the auto leaves it), then
    // at Play it turns to TURRET_TELE_HOME_DEG. D-pad L/R straightens it, Y = "this is HOME" again.
    public static double TURRET_TELE_START_DEG = 90.0;
    public static double TURRET_TELE_HOME_DEG  = 90.0;
    // The turret at HOME (TURRET_TELE_HOME_DEG) points to the robot's: 180 = back, 0 = front
    public static double TURRET_ZERO_FACES_DEG = 180.0;
    public static double TURRET_KP        = 0.03;         // power per degree from the target. Overshoots / shakes? lower it
    public static double TURRET_MAX_POWER = 1.0;          // fastest it turns
    public static double TURRET_NUDGE_DEG_S = 15.0;       // JoJa Tele before Y: D-pad left / right turn speed
    // JoJa Turret Test only
    public static double TURRET_TEST_POWER      = 0.3;    // fastest A / D-pad goes
    public static double TURRET_TEST_SLOW_POWER = 0.12;   // LB / RB speed
    public static double TURRET_MIN_POWER = 0.08;         // smallest power. Stops short? raise it. Wobbles? lower it
    public static double TURRET_TOLERANCE_DEG = 1.0;      // this close = there
    public static double TURRET_STEP_DEG      = 5.0;      // D-pad left / right, per press

    // ====== Blockers (2026-12-09) ======
    // Go UP to block defense from other robots (subsystems/Blocker). Tele-A: B = up / down. Autos: not used.
    public static final String BLOCKER_LEFT_SERVO_NAME  = "leftBlocker";   // CH servo 1
    public static final String BLOCKER_RIGHT_SERVO_NAME = "rightBlocker";  // EH servo 2
    // Right one is mounted mirrored: REVERSE makes the same position number move both blockers the same way.
    public static final Servo.Direction BLOCKER_LEFT_DIRECTION  = Servo.Direction.FORWARD;
    public static final Servo.Direction BLOCKER_RIGHT_DIRECTION = Servo.Direction.REVERSE;
    // Each blocker has its own UP / DOWN (JoJa Blocker Test). UP not measured yet.
    public static double LEFT_BLOCKER_DOWN_POS = 0.46;  // stowed
    public static double RIGHT_BlOCKER_DOWN_POS = 0.49;
    public static double LEFT_BLOCKER_UP_POS   = 0.0;  // blocking
    public static double RIGHT_BLOCKER_UP_POS = 0.0;
    // How fast they move, in servo position per second (0.5 = 0.46 of travel in ~0.9 s). Lower = slower.
    // 0 = full servo speed (no slowing).
    public static double BLOCKER_SPEED_PER_S = 0.85;

    // ====== Battery / voltage compensation (2026-11-09, utils/Battery) ======
    // Intake + indexer + drive powers are scaled by NOMINAL / battery, so they run the same speed as the battery drains.
    // (The flywheel always compensates, to its own FLYWHEEL_NOMINAL_VOLTAGE: its SysId gains depend on it.)
    // Can't create volts the battery doesn't have: at power 1.0 there's nothing left to add.
    public static boolean BATTERY_COMP_ENABLED   = true;
    public static double  BATTERY_NOMINAL_VOLTAGE = 12.5; // the battery level the powers were tuned at
    public static double  BATTERY_LOW_WARNING_V   = 11.8; // Driver Hub warning: swap the battery soon

    // ====== Utilities ======
    public static final double LOOP_HZ = 50.0;
    // Fast loop (2026-11-05, utils/LoopTimer): every loop takes at least LOOP_MIN_PERIOD_MS (steady timing for
    // the flywheel math); hardware reads/writes decide the rest, aim is 5-10 ms. Telemetry (slow: text + sending)
    // only every TELEMETRY_PERIOD_MS. Watch "Loop avg / max ms" on the Driver Hub.
    public static double LOOP_MIN_PERIOD_MS  = 5.0;
    public static double TELEMETRY_PERIOD_MS = 50.0;
    // Motor writes are skipped when the new power is within this of the last one sent (each write is a hub
    // command, ~1-3 ms). Small enough that nothing can feel it.
    public static double MOTOR_WRITE_DEADBAND = 0.005;
    // Current monitor (JoJa Tele): shows amps per motor ("Amps/...") + total. Reads ONE motor per loop
    // (each read is a hub command, ~1-2 ms), so turn it on only while analyzing. Live-tunable in Panels.
    public static boolean CURRENT_MONITOR = false;
    public static final double dt(ElapsedTime t) { return t.seconds(); }
}
