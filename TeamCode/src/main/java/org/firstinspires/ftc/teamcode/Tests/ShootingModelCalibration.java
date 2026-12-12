package org.firstinspires.ftc.teamcode.Tests;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.methods.BallLabels;
import org.firstinspires.ftc.teamcode.methods.BatteryVoltage;
import org.firstinspires.ftc.teamcode.methods.BulkReads;
import org.firstinspires.ftc.teamcode.methods.CalibrationVolleyControl;
import org.firstinspires.ftc.teamcode.methods.CoordinateTurretControl;
import org.firstinspires.ftc.teamcode.methods.Intake;
import org.firstinspires.ftc.teamcode.methods.Launcher;
import org.firstinspires.ftc.teamcode.methods.ManualTurretJog;
import org.firstinspires.ftc.teamcode.methods.ManualTurretPositionHold;
import org.firstinspires.ftc.teamcode.methods.OpModeStorage;
import org.firstinspires.ftc.teamcode.methods.PoseShootingControl;
import org.firstinspires.ftc.teamcode.methods.ProvisionalShootingModel;
import org.firstinspires.ftc.teamcode.methods.ScoringRangeEstimator;
import org.firstinspires.ftc.teamcode.methods.ShootingCalibrationPlan;
import org.firstinspires.ftc.teamcode.methods.ShootingCoordinator;
import org.firstinspires.ftc.teamcode.methods.ShootingModel;
import org.firstinspires.ftc.teamcode.methods.ShootingModelFiles;
import org.firstinspires.ftc.teamcode.methods.ShootingModelStore;
import org.firstinspires.ftc.teamcode.methods.ShootingValidation;
import org.firstinspires.ftc.teamcode.methods.ShootingWaypoints;
import org.firstinspires.ftc.teamcode.methods.Transfer;
import org.firstinspires.ftc.teamcode.methods.WaypointDrive;
import org.firstinspires.ftc.teamcode.methods.WaypointShootingControl;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Pose shooting model: CALIBRATE (find each station's scoring range), VALIDATE (test the saved candidate with the
 * production pose-shot flow) and MANAGE (promote / revert / margin). Mode is chosen during INIT.
 * Everything is logged to /sdcard/FIRST/shooting-model and survives restarts. See doc/pose-shooting-operator-guide.md.
 */
@TeleOp(name = "Shooting | Pose Model Calibration", group = "Diagnostics")
public final class ShootingModelCalibration extends OpMode {
    /** EXPERIMENT: VALIDATE's flow with the compiled, UNVALIDATED provisional model; logs to experiment.csv only. */
    private enum Mode { CALIBRATE, VALIDATE, EXPERIMENT, MANAGE }
    private enum Phase { READY, SHOOTING, LABEL }

    /** Press-and-hold detector for deliberate actions. */
    private static final class Hold {
        private double since = Double.NaN; private boolean fired;
        boolean update(boolean down, double now, double seconds) {
            if (!down) { since = Double.NaN; fired = false; return false; }
            if (Double.isNaN(since)) since = now;
            if (!fired && now - since >= seconds) { fired = true; return true; }
            return false;
        }
        double progress(double now, double seconds) { return Double.isNaN(since) || fired ? 0 : Math.min(1, (now - since) / seconds); }
    }

    private static final List<String> VALIDATION_SPOTS = new ArrayList<>();
    static {
        for (ShootingValidation.Spot s : ShootingValidation.SPOTS) VALIDATION_SPOTS.add(s.id);
        VALIDATION_SPOTS.addAll(Arrays.asList(ShootingValidation.AB_SPOTS));
        VALIDATION_SPOTS.add(ShootingValidation.REPEAT);
    }

    private Follower follower;
    private Launcher launcher;
    private CalibrationVolleyControl volley;
    private DcMotorEx turretMotor;
    private BulkReads bulk;
    private final ManualTurretPositionHold turretHold = new ManualTurretPositionHold();
    private final PoseShootingControl poseShot = new PoseShootingControl();
    private final WaypointShootingControl waypoint = new WaypointShootingControl();
    private final BallLabels labels = new BallLabels();
    private ShootingModelStore store;
    private String storageStatus = "not checked";
    private boolean storageOk;

    private Mode mode = Mode.CALIBRATE;
    private Phase phase = Phase.READY;
    private boolean referenceConfirmed, standaloneStart, lastInitA;
    private int zeroTicks;
    private double driverOffsetRad = Math.PI;
    private String session = "", status = "", lastAction = "";

    // Models
    private ShootingModelStore.Loaded candidate;
    private ShootingModel geometry;
    private ShootingCalibrationPlan plan;

    // Selection
    private int station, spotIndex, benchIndex;
    private ShootingValidation.Mode shotMode = ShootingValidation.Mode.POSE;

    // Context of the volley being labelled
    private double shotX, shotY, shotH, shotDistance, shotSpeed, shotTurret, shotLatency;
    private int shotStation; private String shotSpot = ""; private ShootingValidation.Mode shotKind;
    private boolean volleyFired;

    // Edges and holds
    private boolean lastG1Y, lastG1LB, lastG2Y, lastG2A, lastG2B, lastG2X, lastG2LB, lastG2Up, lastG2Down, lastG2Left, lastG2Right, lastOptions;
    private boolean lastInitUp, lastInitDown;
    private final Hold holdReset = new Hold(), holdUndo = new Hold(), holdSave = new Hold(), holdDiscard = new Hold();
    private final Hold holdZero = new Hold(), holdBenchPass = new Hold(), holdBenchFail = new Hold();
    private final Hold holdPromote = new Hold(), holdRevert = new Hold(), holdMarginUp = new Hold(), holdMarginDown = new Hold();

    @Override public void init() {
        follower = Constants.create(hardwareMap);
        BatteryVoltage battery = new BatteryVoltage(hardwareMap);
        launcher = new Launcher(hardwareMap, battery);
        Transfer transfer = new Transfer(hardwareMap, battery);
        Intake intake = new Intake(hardwareMap, battery);
        ShootingCoordinator shooting = new ShootingCoordinator(launcher, transfer, intake);
        volley = new CalibrationVolleyControl(launcher, transfer, intake, shooting);
        turretMotor = hardwareMap.get(DcMotorEx.class, "TurretRot");
        turretMotor.setPower(0);
        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bulk = new BulkReads(hardwareMap);
        Pose handoff = OpModeStorage.autonomousEndPose;
        boolean validPose = handoff != null && Double.isFinite(handoff.x()) && Double.isFinite(handoff.y())
                && Double.isFinite(handoff.heading());
        referenceConfirmed = validPose && OpModeStorage.turretForwardZeroConfirmed && "RED".equals(OpModeStorage.LastAllegiance);
        zeroTicks = OpModeStorage.turretForwardZeroTicks;
        follower.setPose(validPose ? handoff : new Pose(0, 0, 0));
        follower.manual(0, 0, 0);
        lastInitA = gamepad2.a;
        store = ShootingModelFiles.store();
        checkStorage();
        loadModels();
        session = String.valueOf(System.currentTimeMillis());
        telemetry.setMsTransmissionInterval(100);
        showInit();
    }

    /** Proves the folder can be created, written atomically, read back and renamed on this Control Hub. */
    private void checkStorage() {
        try {
            String probe = "probe " + System.currentTimeMillis();
            store.atomicWrite(store.file("storage-probe.txt"), probe);
            storageOk = probe.equals(store.readText("storage-probe.txt"));
            storageStatus = storageOk ? "OK " + store.directory.getAbsolutePath() : "READ-BACK MISMATCH";
        } catch (Exception e) {
            storageOk = false;
            storageStatus = "FAILED: " + e.getMessage();
        }
    }

    private void loadModels() {
        candidate = store.load(ShootingModelStore.CANDIDATE);
        ShootingModel base = candidate.ok() ? candidate.model : ShootingModel.initialGeometry();
        geometry = base.knotCount() == 0 ? base : base.withKnots(new double[0], new double[0], new double[0]);
        plan = new ShootingCalibrationPlan(geometry);
    }

    @Override public void init_loop() {
        bulk.clear();
        if (gamepad2.a && !lastInitA) {
            standaloneStart = referenceConfirmed = true;
            follower.setPose(PoseFactory.degrees().of(56, 8, 90));
        }
        lastInitA = gamepad2.a;
        boolean up = gamepad1.dpad_up && !lastInitUp, down = gamepad1.dpad_down && !lastInitDown;
        lastInitUp = gamepad1.dpad_up; lastInitDown = gamepad1.dpad_down;
        if (up != down) mode = Mode.values()[(mode.ordinal() + (down ? 1 : Mode.values().length - 1)) % Mode.values().length];
        follower.update();
        showInit();
    }

    private void showInit() {
        telemetry.addData("Mode (GP1 D-pad UP/DOWN)", mode);
        telemetry.addData("Storage", storageStatus);
        telemetry.addData("Field/turret reference", standaloneStart ? "Standalone: (56,8,90), turret zero captured at START"
                : referenceConfirmed ? "RED Auto handoff" : "NOT CONFIRMED - shooting disabled");
        telemetry.addLine("Standalone: place robot at (56,8,90deg), turret ROBOT-FORWARD, tap GP2 A, keep turret still through START.");
        telemetry.addData("Candidate", mode == Mode.EXPERIMENT ? "EXPERIMENT uses " + ProvisionalShootingModel.loaded().describe()
                + " - UNVALIDATED, never used by MainTeleOp" : candidate.describe());
        telemetry.addData("Competition model", ShootingModelFiles.loadCompetition().describe());
        telemetry.update();
    }

    @Override public void start() {
        bulk.clear();
        if (standaloneStart) {
            follower.setPose(PoseFactory.degrees().of(56, 8, 90));
            zeroTicks = turretMotor.getCurrentPosition();
        }
        if (mode == Mode.EXPERIMENT) candidate = ProvisionalShootingModel.loaded();
        follower.manual(0, 0, 0);
        follower.update();
        turretHold.reset((turretMotor.getCurrentPosition() - (double) zeroTicks) / CoordinateTurretControl.TICKS_PER_DEGREE);
        volley.primeManualInputs(gamepad1.left_trigger > .1, gamepad1.right_trigger > .2);
        waypoint.primeVolleyButton(gamepad2.y);
        lastG1Y = gamepad1.y; lastG1LB = gamepad1.left_bumper; lastG2Y = gamepad2.y; lastG2A = gamepad2.a;
        lastG2B = gamepad2.b; lastG2X = gamepad2.x; lastG2LB = gamepad2.left_bumper; lastG2Up = gamepad2.dpad_up;
        lastG2Down = gamepad2.dpad_down; lastG2Left = gamepad2.dpad_left; lastG2Right = gamepad2.dpad_right;
        lastOptions = gamepad1.options;
        configurePoseShot();
        status = mode == Mode.CALIBRATE ? "Pick a station (GP2 D-pad LEFT/RIGHT), drive into its window, GP2 Y to shoot"
                : mode == Mode.EXPERIMENT ? "EXPERIMENT (UNVALIDATED model): pick a spot, drive there, GP1 Y to shoot"
                : testing() ? "Pick a spot (GP2 D-pad LEFT/RIGHT), drive there, GP1 Y to shoot"
                : "Review, then hold GP2 BACK+Y to promote or BACK+X to revert";
    }

    private boolean testing() { return mode == Mode.VALIDATE || mode == Mode.EXPERIMENT; }

    /** Experiment results never mix with validation evidence. */
    private String valLog() { return mode == Mode.EXPERIMENT ? "experiment.csv" : ShootingValidation.LOG; }

    private void configurePoseShot() {
        if (mode == Mode.CALIBRATE) {
            poseShot.setModel(geometry);
            poseShot.setCalibrationSpeed(Double.NaN);   // set per volley when GP2 Y authorizes it
        } else if (mode == Mode.EXPERIMENT) {
            // Supervised evaluation only: all PoseShootingControl readiness checks, cancels and timeouts still apply;
            // the region and distance range still refuse shots the model cannot serve.
            poseShot.setCalibrationSpeed(Double.NaN);
            poseShot.setModel(candidate.ok() ? candidate.model : null);
        } else if (testing()) {
            poseShot.setCalibrationSpeed(Double.NaN);
            poseShot.setModel(candidate.ok() && candidate.model.problems().isEmpty() ? candidate.model : null);
        } else {
            poseShot.setModel(null);
        }
    }

    @Override public void loop() {
        bulk.clear();
        double now = System.nanoTime() / 1e9;
        boolean g1Y = gamepad1.y && !lastG1Y, g1LB = gamepad1.left_bumper && !lastG1LB;
        boolean g2Y = gamepad2.y && !lastG2Y, g2A = gamepad2.a && !lastG2A, g2B = gamepad2.b && !lastG2B;
        boolean g2X = gamepad2.x && !lastG2X, g2LB = gamepad2.left_bumper && !lastG2LB;
        boolean g2Up = gamepad2.dpad_up && !lastG2Up, g2Down = gamepad2.dpad_down && !lastG2Down;
        boolean g2Left = gamepad2.dpad_left && !lastG2Left, g2Right = gamepad2.dpad_right && !lastG2Right;
        lastG1Y = gamepad1.y; lastG1LB = gamepad1.left_bumper; lastG2Y = gamepad2.y; lastG2A = gamepad2.a;
        lastG2B = gamepad2.b; lastG2X = gamepad2.x; lastG2LB = gamepad2.left_bumper; lastG2Up = gamepad2.dpad_up;
        lastG2Down = gamepad2.dpad_down; lastG2Left = gamepad2.dpad_left; lastG2Right = gamepad2.dpad_right;
        if (gamepad1.options && !lastOptions) driverOffsetRad = follower.pose().heading();
        lastOptions = gamepad1.options;

        int ticks = turretMotor.getCurrentPosition();
        double turretSpeed = turretMotor.getVelocity() / CoordinateTurretControl.TICKS_PER_DEGREE;
        boolean turretValid = Double.isFinite(turretSpeed) && turretMotor.getMode() == DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        double turretAngle = (ticks - (double) zeroTicks) / CoordinateTurretControl.TICKS_PER_DEGREE;
        boolean takeover = WaypointShootingControl.driverTakeover(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        boolean manualTurret = ManualTurretJog.requested(gamepad1.dpad_left, gamepad1.dpad_right);
        boolean triggers = gamepad1.left_trigger > .1 || gamepad1.right_trigger > .2;

        if (manualTurret) volley.cancelFeed("Manual turret control");
        if (waypoint.active() && (takeover || gamepad1.b || gamepad1.back || manualTurret)) releaseWaypoint("Waypoint cancelled");
        if (!waypoint.active() && !poseShot.active()) manualDrive();
        follower.update();
        Pose pose = follower.pose();
        double x = pose.x(), y = pose.y(), h = Math.toDegrees(pose.heading());

        // ----- Which press starts a shot in this mode -----
        boolean posePress = false;
        boolean shotAllowed = phase == Phase.READY && referenceConfirmed && storageOk;
        if (mode == Mode.CALIBRATE && g2Y && !gamepad2.back && phase == Phase.READY) {
            ScoringRangeEstimator e = plan.estimator(ShootingCalibrationPlan.replay(readLines(ShootingCalibrationPlan.OBSERVATIONS)), station);
            double next = e.nextSpeed();
            ShootingModel.Solution aim = geometry.aim(x, y, h);
            if (!shotAllowed) status = "Not authorized: " + (storageOk ? "reference not confirmed" : "storage not working");
            else if (!Double.isFinite(next)) status = ShootingCalibrationPlan.name(station) + " needs no more volleys (" + e.status() + ")";
            else if (!plan.inWindow(station, aim.distance))
                status = String.format(Locale.US, "Not authorized: %.1f in is outside %s window %.1f-%.1f",
                        aim.distance, ShootingCalibrationPlan.name(station), plan.windowLo(station), plan.windowHi(station));
            else {
                poseShot.setCalibrationSpeed(next);
                posePress = true;
                status = String.format(Locale.US, "Authorized %s volley at %.0f", ShootingCalibrationPlan.name(station), next);
            }
        }
        if (testing() && phase == Phase.READY) {
            if (shotMode == ShootingValidation.Mode.POSE && g1Y) {
                if (!shotAllowed) status = "Not allowed: reference or storage";
                else posePress = true;
            }
            if (shotMode == ShootingValidation.Mode.WAYPOINT && g1LB && shotAllowed && !takeover) {
                String wanted = VALIDATION_SPOTS.get(spotIndex).substring(2);
                if (waypoint.select(now, x, y, h)) {
                    if (String.valueOf(waypoint.selected().id).equals(wanted)) WaypointDrive.begin(follower, pose, waypoint.selected());
                    else {
                        int nearest = waypoint.selected().id;
                        waypoint.cancel("wrong waypoint");
                        status = "Nearest waypoint is " + nearest + "; drive closer to waypoint " + wanted;
                    }
                }
            }
        }
        if (poseShot.active() && g1Y && testing()) posePress = true;   // Y again cancels

        PoseShootingControl.Inputs in = new PoseShootingControl.Inputs();
        in.now = now; in.x = x; in.y = y; in.heading = h;
        in.poseValid = Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(h);
        in.referenceConfirmed = referenceConfirmed; in.turretValid = turretValid; in.turretDeg = turretAngle;
        in.volleyActive = volley.active(); in.volleyShots = volley.shots(); in.volleyOutcome = volley.outcome();
        in.cancelInput = takeover ? "drive sticks" : gamepad1.b ? "GP1 B" : gamepad1.back ? "GP1 BACK"
                : gamepad1.right_bumper ? "GP1 RB" : manualTurret ? "turret D-pad" : triggers ? "manual intake/transfer" : null;
        in.press = posePress && !volley.active();
        boolean wasPose = poseShot.active();
        poseShot.update(in);
        if (in.press && !poseShot.active()) status = "Pose shot: " + poseShot.result();
        if (poseShot.cancelFeed()) volley.cancelFeed(poseShot.cancelReason());
        if (poseShot.active()) {
            double[] hp = poseShot.holdPose();
            if (!wasPose || !follower.holding()) follower.hold(PoseFactory.degrees().of(hp[0], hp[1], hp[2]));
        } else if (wasPose) {
            WaypointDrive.release(follower);
            turretHold.reset(turretAngle);
        }

        // ----- Waypoint mode (VALIDATE A/B only): the production waypoint flow -----
        boolean wasNavigating = waypoint.active();
        waypoint.update(now, x, y, h, turretAngle, !follower.following());
        if (wasNavigating && !waypoint.active()) releaseWaypoint(waypoint.status());
        if (waypoint.active()) WaypointDrive.maintain(follower, waypoint.selected(), waypoint.state() == WaypointShootingControl.State.HOLDING);
        ShootingWaypoints.Point point = waypoint.selected();
        boolean wpReady = waypoint.ready() && referenceConfirmed && turretValid && !manualTurret;
        boolean poseVolley = poseShot.state() == PoseShootingControl.State.FIRING;
        if (volley.active() && !wpReady && !poseVolley) volley.cancelFeed("Cancelled: waypoint control unavailable");
        boolean wpFire = waypoint.volleyTap(gamepad2.y && testing() && shotMode == ShootingValidation.Mode.WAYPOINT,
                volley.active(), wpReady && phase == Phase.READY);

        // ----- Turret: manual > waypoint > pose > hold -----
        boolean wpAim = waypoint.active() && referenceConfirmed && turretValid && !manualTurret && point != null;
        if (wpAim) turretHold.reset(point.turretDeg);
        boolean poseAim = poseShot.active() && !wpAim && !manualTurret && Double.isFinite(poseShot.turretTargetDeg());
        if (poseAim) turretHold.reset(poseShot.turretTargetDeg());
        if (manualTurret && gamepad1.dpad_left == gamepad1.dpad_right) turretHold.reset(turretAngle);
        double jog = manualTurret ? ManualTurretJog.encoderPower(gamepad1.dpad_left, gamepad1.dpad_right, turretValid) : 0;
        boolean holdValid = turretValid && !gamepad1.back && (manualTurret || referenceConfirmed);
        double power = turretHold.update(turretAngle, turretSpeed, jog, holdValid);
        turretMotor.setPower(CoordinateTurretControl.motorPower(turretAngle, power, -1));

        // ----- Volley -----
        boolean fire = poseShot.fireEdge() || wpFire;
        if (fire) beginShotRecord(x, y, h, point, wpFire);
        double target = poseShot.active() ? poseShot.flywheelTarget() : point != null && waypoint.active() ? point.velocityTicksPerSecond : 0;
        volley.setWheelPrepared(poseShot.prepareWheel());
        boolean wasVolley = volley.active();
        volley.update(gamepad1.left_trigger > .1, gamepad1.right_trigger > .2, fire,
                (gamepad1.b || gamepad1.right_bumper) && !manualTurret, gamepad1.back, target);
        if (phase == Phase.SHOOTING && wasVolley && !volley.active()) {
            phase = Phase.LABEL;
            labels.clear();
            shotLatency = shotKind == ShootingValidation.Mode.POSE ? poseShot.lastLatency() : Double.NaN;
            status = "Label each ball on GP2, then Y to save. Volley: " + volley.outcome();
            if (waypoint.active()) releaseWaypoint("Volley finished");
        }
        if (phase == Phase.SHOOTING && !volley.active() && !poseShot.active() && !waypoint.active() && !fire && !volleyFired) phase = Phase.READY;
        volleyFired = false;

        // ----- Operator (GP2) -----
        if (phase == Phase.LABEL) labelInput(now, g2A, g2B, g2X, g2Y, g2LB, g2Up, g2Down, g2Left, g2Right);
        else if (phase == Phase.READY) readyInput(now, g2A, g2X, g2Left, g2Right, g2Up, g2Down, turretAngle);

        showTelemetry(now, x, y, h, turretAngle);
    }

    private void beginShotRecord(double x, double y, double h, ShootingWaypoints.Point point, boolean waypointShot) {
        phase = Phase.SHOOTING;
        volleyFired = true;
        if (!waypointShot && poseShot.locked() != null) {
            shotX = poseShot.lockedX(); shotY = poseShot.lockedY(); shotH = poseShot.lockedHeading();
            shotDistance = poseShot.locked().distance; shotSpeed = poseShot.locked().speed; shotTurret = poseShot.locked().turretDeg;
            shotKind = ShootingValidation.Mode.POSE;
        } else {
            shotX = x; shotY = y; shotH = h;
            shotDistance = geometry.aim(x, y, h).distance;
            shotSpeed = point == null ? Double.NaN : point.velocityTicksPerSecond;
            shotTurret = point == null ? Double.NaN : point.turretDeg;
            shotKind = ShootingValidation.Mode.WAYPOINT;
        }
        shotStation = station;
        shotSpot = VALIDATION_SPOTS.get(spotIndex);
    }

    private void labelInput(double now, boolean a, boolean b, boolean x, boolean y, boolean lb,
                            boolean up, boolean down, boolean left, boolean right) {
        if (a) labels.add(BallLabels.Label.HIT);
        if (down) labels.add(BallLabels.Label.SHORT);
        if (up) labels.add(BallLabels.Label.LONG);
        if (left || right) labels.add(BallLabels.Label.LATERAL);
        if (b) labels.add(BallLabels.Label.OTHER);
        if (x) labels.add(BallLabels.Label.NOT_FIRED);
        if (lb) labels.undo();
        if (holdDiscard.update(gamepad2.back, now, 1.0)) {
            phase = Phase.READY; labels.clear(); status = "Volley discarded (not saved)"; return;
        }
        if (y && !gamepad2.back) {
            if (!labels.complete()) { status = "Label all 4 balls before saving"; return; }
            int hit = labels.count(BallLabels.Label.HIT), sh = labels.count(BallLabels.Label.SHORT),
                    lg = labels.count(BallLabels.Label.LONG), lat = labels.count(BallLabels.Label.LATERAL),
                    other = labels.count(BallLabels.Label.OTHER), nf = labels.count(BallLabels.Label.NOT_FIRED);
            long utc = System.currentTimeMillis();
            boolean saved;
            if (mode == Mode.CALIBRATE) {
                saved = append(ShootingCalibrationPlan.OBSERVATIONS, ShootingCalibrationPlan.HEADER,
                        ShootingCalibrationPlan.volley(utc, session, shotStation, shotX, shotY, shotH, shotDistance, shotSpeed,
                                hit, sh, lg, lat, other, nf).csv());
            } else {
                saved = append(valLog(), ShootingValidation.HEADER,
                        ShootingValidation.volley(utc, session, candidate.model.fingerprint(), shotSpot, shotKind,
                                shotX, shotY, shotH, shotDistance, shotSpeed, shotTurret, hit, sh, lg, lat, other, nf, shotLatency).csv());
            }
            if (saved) { phase = Phase.READY; labels.clear(); status = "Saved: " + hit + "/4 hit"; }
        }
    }

    private void readyInput(double now, boolean a, boolean x, boolean left, boolean right, boolean up, boolean down, double turretAngle) {
        boolean back = gamepad2.back;
        if (mode == Mode.CALIBRATE) {
            if (left != right) station = (station + (right ? 1 : ShootingCalibrationPlan.STATIONS - 1)) % ShootingCalibrationPlan.STATIONS;
            if (holdReset.update(back && !gamepad2.y, now, 1.0)
                    && append(ShootingCalibrationPlan.OBSERVATIONS, ShootingCalibrationPlan.HEADER,
                    ShootingCalibrationPlan.reset(System.currentTimeMillis(), session, station).csv()))
                status = ShootingCalibrationPlan.name(station) + " reset: its volleys no longer count";
            if (holdUndo.update(gamepad2.left_bumper, now, 1.0)
                    && append(ShootingCalibrationPlan.OBSERVATIONS, ShootingCalibrationPlan.HEADER,
                    ShootingCalibrationPlan.undo(System.currentTimeMillis(), session, station).csv()))
                status = "Removed the last saved volley of " + ShootingCalibrationPlan.name(station);
            if (holdSave.update(back && gamepad2.y, now, 1.5)) saveCandidate();
        } else if (testing()) {
            if (left != right) {
                spotIndex = (spotIndex + (right ? 1 : VALIDATION_SPOTS.size() - 1)) % VALIDATION_SPOTS.size();
                shotMode = ShootingValidation.Mode.POSE;
            }
            String spot = VALIDATION_SPOTS.get(spotIndex);
            boolean ab = Arrays.asList(ShootingValidation.AB_SPOTS).contains(spot);
            if (x && !back && ab) shotMode = shotMode == ShootingValidation.Mode.POSE ? ShootingValidation.Mode.WAYPOINT : ShootingValidation.Mode.POSE;
            if (up != down) benchIndex = (benchIndex + (down ? 1 : ShootingValidation.BENCH_CHECKS.size() - 1)) % ShootingValidation.BENCH_CHECKS.size();
            if (candidate.ok()) {
                String fp = candidate.model.fingerprint();
                if (holdZero.update(back && gamepad2.a, now, 1.0)
                        && append(valLog(), ShootingValidation.HEADER,
                        ShootingValidation.zeroCheck(System.currentTimeMillis(), session, fp, turretAngle).csv()))
                    status = String.format(Locale.US, "Turret zero check recorded: %.2f deg", turretAngle);
                String check = ShootingValidation.BENCH_CHECKS.get(benchIndex);
                if (holdBenchPass.update(back && gamepad2.x, now, 1.0)
                        && append(valLog(), ShootingValidation.HEADER,
                        ShootingValidation.bench(System.currentTimeMillis(), session, fp, check, true).csv()))
                    status = check + " recorded PASS";
                if (holdBenchFail.update(back && gamepad2.b, now, 1.0)
                        && append(valLog(), ShootingValidation.HEADER,
                        ShootingValidation.bench(System.currentTimeMillis(), session, fp, check, false).csv()))
                    status = check + " recorded FAIL";
            }
        } else {
            if (holdPromote.update(back && gamepad2.y, now, 2.0)) promote();
            if (holdRevert.update(back && gamepad2.x, now, 2.0)) revert();
            if (holdMarginUp.update(back && gamepad2.dpad_up, now, 1.0)) changeMargin(1);
            if (holdMarginDown.update(back && gamepad2.dpad_down, now, 1.0)) changeMargin(-1);
        }
    }

    private void saveCandidate() {
        ShootingCalibrationPlan.State st = ShootingCalibrationPlan.replay(readLines(ShootingCalibrationPlan.OBSERVATIONS));
        List<String> problems = plan.calibrationProblems(st);
        if (!problems.isEmpty()) { status = "NOT SAVED: " + problems.get(0); lastAction = status; return; }
        try {
            int v = store.saveCandidate(plan.candidate(st), plan.candidateMeta(st, session));
            loadModels();
            status = lastAction = "Saved candidate v" + v + " " + candidate.model.fingerprint() + ". Next: VALIDATE mode.";
        } catch (Exception e) {
            status = lastAction = "NOT SAVED: " + e.getMessage();
        }
    }

    private ShootingValidation.Summary summary() {
        if (!candidate.ok()) return null;
        return ShootingValidation.summarize(ShootingValidation.read(readLines(valLog()), candidate.model.fingerprint()), candidate.model);
    }

    private void promote() {
        ShootingValidation.Summary s = summary();
        if (s == null) { lastAction = "Not promoted: no candidate (" + candidate.describe() + ")"; return; }
        try {
            lastAction = store.promote(s.fingerprint, s.passed(), s.promotionMeta());
            if (lastAction.startsWith("Promoted")) {
                store.atomicWrite(store.file("ShootingModelBackup.java.txt"),
                        ShootingModelStore.javaBackupSource(store.readText(ShootingModelStore.VALIDATED)));
                lastAction += "; compiled-backup source written to ShootingModelBackup.java.txt";
            }
        } catch (Exception e) {
            lastAction = "Not promoted: " + e.getMessage() + " (last validated model untouched)";
        }
    }

    private void revert() {
        try { lastAction = store.revert(); }
        catch (Exception e) { lastAction = "Not reverted: " + e.getMessage(); }
    }

    /** Margin changes create a new candidate version and fingerprint: all earlier validation stops counting. */
    private void changeMargin(int delta) {
        if (!candidate.ok()) { lastAction = "No candidate to change"; return; }
        double m = candidate.model.marginIn + delta;
        if (m < 0 || m > 8) { lastAction = "Margin must stay within 0-8 in"; return; }
        try {
            ShootingModel changed = candidate.model.withMargin(m);
            int v = store.saveCandidate(changed, candidate.meta);
            loadModels();
            lastAction = String.format(Locale.US, "Margin %.0f in saved as candidate v%d; it must be validated again", m, v);
        } catch (Exception e) {
            lastAction = "Margin not changed: " + e.getMessage();
        }
    }

    private boolean append(String file, String header, String line) {
        cache.remove(file);
        try {
            store.appendLine(file, header, line);
            return true;
        } catch (Exception e) {
            status = "SAVE FAILED (" + e.getMessage() + "); volley still on screen, try Y again";
            return false;
        }
    }

    /** Logs are re-read only after this OpMode appends to them (or once at start), not every loop. */
    private final java.util.Map<String, List<String>> cache = new java.util.HashMap<>();

    private List<String> readLines(String file) {
        List<String> c = cache.get(file);
        if (c != null) return c;
        try { c = store.readLines(file); }
        catch (Exception e) { status = "Read failed: " + e.getMessage(); return new ArrayList<>(); }
        cache.put(file, c);
        return c;
    }

    private void releaseWaypoint(String reason) {
        waypoint.cancel(reason);
        volley.cancelFeed(reason);
        turretHold.reset((turretMotor.getCurrentPosition() - (double) zeroTicks) / CoordinateTurretControl.TICKS_PER_DEGREE);
        WaypointDrive.release(follower);
    }

    private void manualDrive() {
        if (!Double.isFinite(follower.pose().heading())) { follower.manual(0, 0, 0); follower.drivetrain.stop(); return; }
        DrivePowers powers = ManualDrive.fieldCentric(gamepad1.left_stick_y, gamepad1.left_stick_x,
                -gamepad1.right_stick_x, follower.pose().heading() - driverOffsetRad);
        follower.manual(powers);
        ManualDrive.driveOrHold(follower, powers);
    }

    private void showTelemetry(double now, double x, double y, double h, double turretAngle) {
        if (mode == Mode.EXPERIMENT) telemetry.addLine("*** EXPERIMENTAL UNVALIDATED MODEL - supervised testing only ***");
        telemetry.addData("Mode / phase", "%s / %s", mode, phase);
        telemetry.addData("Status", status);
        telemetry.addData("Pose shot", "%s | %s", poseShot.state(), poseShot.result());
        telemetry.addData("Robot X / Y / heading", "%.1f / %.1f / %.1f", x, y, h);
        telemetry.addData("Turret / flywheel", "%.2f deg / %.0f ticks/s", turretAngle, launcher.getMeasuredVelocity());
        if (phase == Phase.LABEL) {
            telemetry.addData("Balls", labels.text());
            telemetry.addLine("GP2: A hit | DOWN short | UP long | LEFT/RIGHT lateral | B other | X not fired");
            telemetry.addLine("GP2: LB undo label | Y save | hold BACK 1 s discard");
        }
        if (mode == Mode.CALIBRATE) calibrationTelemetry(x, y, h);
        else if (testing()) validationTelemetry(x, y, h);
        else managerTelemetry();
        telemetry.update();
    }

    private void calibrationTelemetry(double x, double y, double h) {
        ShootingCalibrationPlan.State st = ShootingCalibrationPlan.replay(readLines(ShootingCalibrationPlan.OBSERVATIONS));
        ShootingModel.Solution aim = geometry.aim(x, y, h);
        ScoringRangeEstimator e = plan.estimator(st, station);
        boolean in = plan.inWindow(station, aim.distance);
        telemetry.addData("Station (GP2 LEFT/RIGHT)", "%s: %.1f-%.1f in | now %.1f in %s", ShootingCalibrationPlan.name(station),
                plan.windowLo(station), plan.windowHi(station), aim.distance,
                in ? "IN WINDOW" : aim.distance < plan.windowLo(station) ? "-> move FARTHER" : "-> move CLOSER");
        double next = e.nextSpeed();
        telemetry.addData("Next volley speed", Double.isFinite(next) ? String.format(Locale.US, "%.0f (GP2 Y authorizes and shoots)", next) : "none - station done or needs review");
        telemetry.addData("This station", e.summary());
        for (int i = 0; i < ShootingCalibrationPlan.STATIONS; i++)
            telemetry.addData(ShootingCalibrationPlan.name(i), plan.estimator(st, i).summary());
        List<String> problems = plan.calibrationProblems(st);
        telemetry.addData("Candidate", problems.isEmpty() ? "READY - hold GP2 BACK+Y 1.5 s to save" : problems.size() + " open: " + problems.get(0));
        telemetry.addLine("GP2: hold LB 1 s undo last volley | hold BACK 1 s reset station");
        if (st.skippedLines > 0) telemetry.addData("Log lines skipped", st.skippedLines);
    }

    private void validationTelemetry(double x, double y, double h) {
        if (!candidate.ok()) { telemetry.addData("Candidate", "NONE - " + candidate.describe()); return; }
        telemetry.addData("Validating", "%s", candidate.describe());
        String spot = VALIDATION_SPOTS.get(spotIndex);
        ShootingValidation.Spot def = ShootingValidation.spot(spot.equals(ShootingValidation.REPEAT) ? "V1" : spot);
        if (def != null)
            telemetry.addData("Spot (GP2 LEFT/RIGHT)", "%s (%s) at (%.1f, %.1f): you are %.1f in away", spot, def.role,
                    def.x, def.y, Math.hypot(x - def.x, y - def.y));
        else telemetry.addData("Spot (GP2 LEFT/RIGHT)", "%s: drive near waypoint %s; GP2 X mode %s (%s)", spot,
                spot.substring(2), shotMode, shotMode == ShootingValidation.Mode.POSE ? "GP1 Y" : "GP1 LB then GP2 Y");
        ShootingModel.Solution here = candidate.model.evaluate(x, y, h);
        telemetry.addData("Model here", here.ok() ? String.format(Locale.US, "OK d=%.1f speed %.0f", here.distance, here.speed) : here.reason);
        telemetry.addData("Bench check (GP2 UP/DOWN)", "%s: hold BACK+X pass, BACK+B fail", ShootingValidation.BENCH_CHECKS.get(benchIndex));
        telemetry.addLine("Hold GP2 BACK+A 1 s with turret jogged to its forward mark: zero check");
        ShootingValidation.Summary s = summary();
        if (s == null) return;
        telemetry.addData("Still to shoot", s.todo().isEmpty() ? "none" : s.todo().toString());
        for (ShootingValidation.Criterion c : s.criteria) telemetry.addLine(c.toString());
        boolean shootingOk = true;   // the provisional model fails model_usable by design (incomplete coverage)
        for (ShootingValidation.Criterion c : s.criteria)
            if (!c.name.equals("model_usable") && c.verdict != ShootingValidation.Verdict.PASS) shootingOk = false;
        telemetry.addData(mode == Mode.EXPERIMENT ? "Preliminary result" : "Validation", mode == Mode.EXPERIMENT
                ? (shootingOk ? "shooting criteria met (still UNVALIDATED: calibrate before competition)" : "shooting criteria not met yet")
                : s.passed() ? "PASSED - promote in MANAGE mode" : "not passed");
    }

    private void managerTelemetry() {
        telemetry.addData("Storage", storageStatus);
        telemetry.addData("Candidate", candidate.describe());
        telemetry.addData("Validated", store.load(ShootingModelStore.VALIDATED).describe());
        telemetry.addData("Previous", store.load(ShootingModelStore.PREVIOUS).describe());
        telemetry.addData("MainTeleOp will use", ShootingModelFiles.loadCompetition().describe());
        if (candidate.ok()) telemetry.addData("Candidate margin", "%.0f in (hold GP2 BACK+UP/DOWN 1 s; requires re-validation)", candidate.model.marginIn);
        ShootingValidation.Summary s = summary();
        if (s != null) {
            telemetry.addData("Candidate validation", s.passed() ? "PASSED" : "NOT PASSED");
            for (ShootingValidation.Criterion c : s.criteria) telemetry.addLine(c.toString());
        }
        telemetry.addLine("Hold GP2 BACK+Y 2 s: promote | BACK+X 2 s: revert to previous");
        telemetry.addData("Last action", lastAction);
    }

    @Override public void stop() {
        if (volley != null) volley.stop();
        if (turretMotor != null) turretMotor.setPower(0);
        if (follower != null) {
            OpModeStorage.autonomousEndPose = follower.pose();
            follower.stop(); follower.drivetrain.stop();
        }
        if (referenceConfirmed) {
            OpModeStorage.LastAllegiance = "RED";
            OpModeStorage.turretForwardZeroTicks = zeroTicks;
            OpModeStorage.turretForwardZeroConfirmed = true;
        }
    }
}
