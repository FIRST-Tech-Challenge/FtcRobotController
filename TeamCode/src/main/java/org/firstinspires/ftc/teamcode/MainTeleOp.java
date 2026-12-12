package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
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
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.methods.BatteryVoltage;
import org.firstinspires.ftc.teamcode.methods.BulkReads;
import org.firstinspires.ftc.teamcode.methods.CalibrationVolleyControl;
import org.firstinspires.ftc.teamcode.methods.CoordinateTurretControl;
import org.firstinspires.ftc.teamcode.methods.Intake;
import org.firstinspires.ftc.teamcode.methods.Launcher;
import org.firstinspires.ftc.teamcode.methods.OpModeStorage;
import org.firstinspires.ftc.teamcode.methods.PoseShootingControl;
import org.firstinspires.ftc.teamcode.methods.ProvisionalShootingModel;
import org.firstinspires.ftc.teamcode.methods.ShootingModelFiles;
import org.firstinspires.ftc.teamcode.methods.ShootingModelStore;
import org.firstinspires.ftc.teamcode.methods.ShootingCoordinator;
import org.firstinspires.ftc.teamcode.methods.ShootingWaypoints;
import org.firstinspires.ftc.teamcode.methods.Transfer;
import org.firstinspires.ftc.teamcode.methods.ManualTurretPositionHold;
import org.firstinspires.ftc.teamcode.methods.TurretHoldControl;
import org.firstinspires.ftc.teamcode.methods.ManualTurretJog;
import org.firstinspires.ftc.teamcode.methods.WaypointShootingControl;
import org.firstinspires.ftc.teamcode.methods.WaypointTurretCorrections;
import org.firstinspires.ftc.teamcode.methods.WaypointDrive;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Locale;

/**
 * Recorded RED_SCORING waypoints (GP1 LB, unchanged) plus pose shooting (GP1 Y): hold the current pose, aim the
 * turret geometrically and pick the flywheel speed from the validated distance model. No Limelight.
 */
@TeleOp(name = "MainTeleOp")
public class MainTeleOp extends OpMode {
    private static final double GRAPH_PERIOD_SECONDS = 0.1;
    private TelemetryManager panelsTelemetry;
    private double nextGraphTime;
    private Follower follower;
    private Launcher launcher;
    private Transfer transfer;
    private Intake intake;
    private ShootingCoordinator shooting;
    private CalibrationVolleyControl volley;
    private DcMotorEx turretMotor;
    private Servo led;
    private BulkReads bulk;
    private final WaypointTurretCorrections turretCorrections = new WaypointTurretCorrections();
    private boolean lastManualTurret;
    private final WaypointShootingControl waypoint = new WaypointShootingControl();
    // Shared validated hold settings, including during manual driving between waypoints.
    private final ManualTurretPositionHold turretHold = new ManualTurretPositionHold();
    private String turretStatus = "DISABLED";
    private boolean referenceConfirmed, standaloneStart, lastInitA;
    private boolean lastSelect, lastRamp, lastHold, lastOptions;
    private boolean isRumbling;
    private int zeroTicks;
    private double driverOffsetRad = Math.PI;
    private String actionStatus = "Select a waypoint with GP1 left bumper";
    /**
     * GP1 D-pad UP toggles pose shooting (GP1 Y) at runtime. OFF at every start: GP1 Y then does nothing and
     * MainTeleOp behaves as the waypoint-only version. Turning it OFF mid-shot cancels that shot.
     */
    private boolean poseShootingEnabled = false;
    private boolean lastPoseToggle, experimentalModel;
    // Pose shooting (GP1 Y). Only a VALIDATED model is ever loaded; with none, GP1 Y is refused.
    private final PoseShootingControl poseShot = new PoseShootingControl();
    private ShootingModelStore.Loaded shootingModel;
    private ShootingModelStore eventStore;
    private boolean lastPoseButton, eventLogFailed;
    private String sessionId = "";

    @Override public void init() {
        turretCorrections.clear();
        lastManualTurret = false;
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        follower = Constants.create(hardwareMap);
        BatteryVoltage battery = new BatteryVoltage(hardwareMap);
        launcher = new Launcher(hardwareMap, battery);
        transfer = new Transfer(hardwareMap, battery);
        intake = new Intake(hardwareMap, battery);
        shooting = new ShootingCoordinator(launcher, transfer, intake);
        volley = new CalibrationVolleyControl(launcher, transfer, intake, shooting);
        turretMotor = hardwareMap.get(DcMotorEx.class, "TurretRot");
        turretMotor.setPower(0);
        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        led = hardwareMap.get(Servo.class, "led");
        bulk = new BulkReads(hardwareMap);
        Pose handoff = OpModeStorage.autonomousEndPose;
        boolean validPose = finitePose(handoff);
        referenceConfirmed = validPose && OpModeStorage.turretForwardZeroConfirmed
                && "RED".equals(OpModeStorage.LastAllegiance);
        zeroTicks = OpModeStorage.turretForwardZeroTicks;
        follower.setPose(validPose ? handoff : new Pose(0, 0, 0));
        follower.manual(0, 0, 0);
        lastInitA = gamepad2.a;
        shootingModel = ShootingModelFiles.loadCompetition();
        // A VALIDATED model always wins. Without one, the EXPERIMENTAL provisional model (11 Dec 11 waypoints)
        // is used, only while pose shooting is toggled ON, with a warning on telemetry.
        experimentalModel = !shootingModel.validated();
        if (experimentalModel) shootingModel = ProvisionalShootingModel.loaded();
        poseShot.setModel(shootingModel.ok() ? shootingModel.model : null);
        eventStore = ShootingModelFiles.store();
        poseShootingEnabled = false;
        sessionId = String.valueOf(System.currentTimeMillis());
        telemetry.setMsTransmissionInterval(100);
        showInit();
    }

    @Override public void init_loop() {
        bulk.clear();
        // Explicit standalone reference only, while physically at the calibration start pose.
        if (gamepad2.a && !lastInitA) {
            standaloneStart = referenceConfirmed = true;
            follower.setPose(PoseFactory.degrees().of(56, 8, 90));
        }
        lastInitA = gamepad2.a;
        follower.update();
        showInit();
    }

    private void showInit() {
        telemetry.addData("Waypoint bank", ShootingWaypoints.ALL.size() + " recorded RED_SCORING points; tags 30-33 only");
        telemetry.addData("Field/turret reference", standaloneStart ? "Standalone setup: forward zero captured at START"
                : referenceConfirmed ? "RED Auto pose and forward-zero handoff"
                : "NOT CONFIRMED: waypoint movement/shooting disabled");
        telemetry.addLine("Standalone test: physically place at (56,8,90deg), turret ROBOT-FORWARD;");
        telemetry.addLine("then tap GP2 A during INIT and leave the turret forward through START.");
        telemetry.addLine("GP1 left bumper: nearest waypoint, drive + hold. Sticks or GP1 B: take over.");
        telemetry.addLine("GP1 LT: intake | RT: transfer | BACK: stop all | GP2 Y: paced volley");
        telemetry.addLine("GP1 LEFT/RIGHT: adjust turret; after arrival, release to save for this TeleOp only.");
        telemetry.addLine("Panels > Graph: Turret error (deg), tolerance +/-0.25, and Turret aim active");
        telemetry.addData("Pose shooting model (GP1 Y)", modelText());
        telemetry.addLine("Pose shooting starts OFF; GP1 D-pad UP toggles it after START.");
        telemetry.update();
    }

    @Override public void start() {
        bulk.clear();
        if (standaloneStart) {
            // INIT A explicitly confirmed this physical pose; no reference changes occur in loop().
            follower.setPose(PoseFactory.degrees().of(56, 8, 90));
            zeroTicks = turretMotor.getCurrentPosition();
        }
        follower.manual(0, 0, 0);
        follower.update();
        lastSelect = gamepad1.left_bumper; waypoint.primeVolleyButton(gamepad2.y);
        lastRamp = gamepad1.a; lastHold = gamepad1.x;
        lastOptions = gamepad1.options;
        lastPoseButton = gamepad1.y;
        lastPoseToggle = gamepad1.dpad_up;   // held through START is not a toggle
        intake.sneakyEh(); // Command the ramp UP so its real position matches the tracked state.
        intake.rampFix(gamepad2.dpad_up, gamepad2.dpad_down); // Prime: a held D-pad is not a press.
        volley.primeManualInputs(gamepad1.left_trigger > .1, gamepad1.right_trigger > .2);
        turretHold.reset((turretMotor.getCurrentPosition() - (double) zeroTicks)
                / CoordinateTurretControl.TICKS_PER_DEGREE);
        nextGraphTime = 0;
    }

    @Override public void loop() {
        bulk.clear();
        double now = System.nanoTime() / 1e9;
        boolean select = gamepad1.left_bumper && !lastSelect;
        if (gamepad1.dpad_up && !lastPoseToggle) {
            poseShootingEnabled = !poseShootingEnabled;
            if (!poseShootingEnabled && poseShot.active()) {
                poseShot.abort("Cancelled: pose shooting turned OFF", now);
                volley.cancelFeed("Cancelled: pose shooting turned OFF");
                WaypointDrive.release(follower);
            }
            actionStatus = "Pose shooting (GP1 Y) " + (!poseShootingEnabled ? "OFF"
                    : poseShot.model() == null ? "ON, but no model loaded: GP1 Y will be refused"
                    : experimentalModel ? "ON with EXPERIMENTAL UNVALIDATED model" : "ON");
        }
        lastPoseToggle = gamepad1.dpad_up;
        boolean posePress = poseShootingEnabled && gamepad1.y && !lastPoseButton;
        lastPoseButton = gamepad1.y;
        boolean volleyButton = gamepad2.y;
        boolean ramp = gamepad1.a && !lastRamp, hold = gamepad1.x && !lastHold;
        lastSelect = gamepad1.left_bumper;
        lastRamp = gamepad1.a; lastHold = gamepad1.x;
        int turretTicks = turretMotor.getCurrentPosition();
        double turretSpeed = turretMotor.getVelocity() / CoordinateTurretControl.TICKS_PER_DEGREE;
        boolean turretValid = Double.isFinite(turretSpeed)
                && turretMotor.getMode() == DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        boolean takeover = WaypointShootingControl.driverTakeover(gamepad1.left_stick_y,
                gamepad1.left_stick_x, gamepad1.right_stick_x);
        boolean cancelNavigation = gamepad1.b || gamepad1.back;
        boolean manualTurret = ManualTurretJog.requested(gamepad1.dpad_left, gamepad1.dpad_right);
        if (manualTurret && !lastManualTurret && waypoint.ready() && referenceConfirmed
                && turretValid && !takeover && !cancelNavigation) {
            Pose anchor = follower.pose();
            turretCorrections.begin(waypoint.selected(), anchor.x(), anchor.y(), Math.toDegrees(anchor.heading()));
        }
        lastManualTurret = manualTurret;
        if (manualTurret) {
            if (waypoint.active()) releaseWaypoint("Manual turret control");
            volley.cancelFeed("Manual turret control"); // Preserve wheel state; block held triggers.
            actionStatus = turretCorrections.editing() != null
                    ? "Adjusting waypoint " + turretCorrections.editing().id + "; release D-pad to save this run"
                    : "Manual turret only: arrive at a waypoint before learning an adjustment";
        }
        if (waypoint.active() && (takeover || cancelNavigation))
            releaseWaypoint(takeover ? "Driver stick takeover" : "Cancelled by operator");
        if (gamepad1.options && !lastOptions) driverOffsetRad = follower.pose().heading();
        lastOptions = gamepad1.options;
        if (posePress && !poseShot.active() && waypoint.active() && !volley.active())
            releaseWaypoint("Switched to pose shooting");
        if (!waypoint.active() && !poseShot.active()) manualDrive();
        follower.update(); // Fresh Pinpoint-backed field pose before choosing a waypoint.
        Pose pose = follower.pose();
        double turretAngle = (turretTicks - (double) zeroTicks)
                / CoordinateTurretControl.TICKS_PER_DEGREE;
        ShootingWaypoints.Point edit = turretCorrections.editing();
        if (turretCorrections.update(now, manualTurret, gamepad1.dpad_left != gamepad1.dpad_right,
                pose.x(), pose.y(), Math.toDegrees(pose.heading()), turretAngle, turretSpeed,
                turretValid && referenceConfirmed, takeover || cancelNavigation)) {
            actionStatus = "Saved turret angle for waypoint " + edit.id + " for this TeleOp only";
        } else if (edit != null && turretCorrections.editing() == null) {
            actionStatus = "Turret adjustment not saved: robot moved or reference/motor data became invalid";
        }
        if (select && poseShot.active()) {
            // GP1 LB cancels a pose shot and selects a waypoint in the same press.
            poseShot.abort("Cancelled by GP1 LB", now);
            volley.cancelFeed("Cancelled by GP1 LB");
            WaypointDrive.release(follower);
        }
        if (select && turretCorrections.pending()) {
            actionStatus = "Wait for turret adjustment to save, then tap left bumper again";
        } else if (select && !takeover && !cancelNavigation && !manualTurret) {
            if (!referenceConfirmed) actionStatus = "NOT SELECTED: confirm RED field pose and turret forward zero during INIT";
            else if (waypoint.select(now, pose.x(), pose.y(), Math.toDegrees(pose.heading()))) {
                turretCorrections.cancelEdit();
                volley.cancelFeed("Cancelled: new waypoint selected");
                beginWaypoint(pose, waypoint.selected());
            } else actionStatus = "NOT SELECTED: invalid Pinpoint pose";
        } else if (select && takeover) actionStatus = "Release drive sticks, then tap the left bumper again";

        intake.rampFix(gamepad2.dpad_up, gamepad2.dpad_down);

        boolean wasNavigating = waypoint.active();
        waypoint.update(now, pose.x(), pose.y(), Math.toDegrees(pose.heading()), turretAngle,
                !follower.following());
        if (wasNavigating && !waypoint.active()) releaseWaypoint(waypoint.status());
        if (waypoint.active()) WaypointDrive.maintain(follower, waypoint.selected(),
                waypoint.state() == WaypointShootingControl.State.HOLDING);

        // Pose shooting: every readiness condition is re-checked inside update() on every loop.
        boolean triggers = gamepad1.left_trigger > .1 || gamepad1.right_trigger > .2;
        PoseShootingControl.Inputs poseIn = new PoseShootingControl.Inputs();
        poseIn.now = now;
        poseIn.x = pose.x(); poseIn.y = pose.y(); poseIn.heading = Math.toDegrees(pose.heading());
        poseIn.poseValid = finitePose(pose);
        poseIn.referenceConfirmed = referenceConfirmed;
        poseIn.turretValid = turretValid;
        poseIn.turretDeg = turretAngle;
        poseIn.volleyActive = volley.active();
        poseIn.volleyShots = volley.shots();
        poseIn.volleyOutcome = volley.outcome();
        poseIn.cancelInput = takeover ? "drive sticks" : gamepad1.b ? "GP1 B" : gamepad1.back ? "GP1 BACK"
                : gamepad1.right_bumper ? "GP1 RB" : manualTurret ? "turret D-pad" : select ? "GP1 LB"
                : triggers ? "manual intake/transfer" : null;
        if (posePress && !poseShot.active() && volley.active()) {
            actionStatus = "GP1 Y ignored: a volley is already running";
            posePress = false;
        }
        poseIn.press = posePress;
        boolean wasPoseActive = poseShot.active();
        poseShot.update(poseIn);
        if (posePress || wasPoseActive != poseShot.active()) actionStatus = "Pose shot: " + poseShot.result();
        if (poseShot.cancelFeed()) volley.cancelFeed(poseShot.cancelReason());
        if (poseShot.active()) {
            double[] h = poseShot.holdPose();
            if (!wasPoseActive || !follower.holding())
                follower.hold(PoseFactory.degrees().of(h[0], h[1], h[2]));
            actionStatus = "Pose shot " + poseShot.state();
        } else if (wasPoseActive) {
            WaypointDrive.release(follower);
            turretHold.reset(turretAngle);
        }
        logPoseEvents();

        ShootingWaypoints.Point point = waypoint.selected();
        // Per-run correction overrides only this point's robot-relative turret angle.
        double turretError = point == null ? Double.NaN : turretCorrections.target(point) - turretAngle;
        boolean turretAimActive = waypoint.active() && referenceConfirmed && turretValid && !manualTurret;
        if (turretAimActive) turretHold.reset(turretCorrections.target(point));
        // Priority: manual jog > waypoint aim > pose aim > position hold. Pose and waypoint are never both active.
        boolean poseAimActive = poseShot.active() && !turretAimActive && !manualTurret
                && Double.isFinite(poseShot.turretTargetDeg());
        if (poseAimActive) turretHold.reset(poseShot.turretTargetDeg());
        // Opposing manual buttons still command zero; release holds the latest measured position.
        if (manualTurret && gamepad1.dpad_left == gamepad1.dpad_right) turretHold.reset(turretAngle);
        double jogPower = manualTurret ? ManualTurretJog.encoderPower(
                gamepad1.dpad_left, gamepad1.dpad_right, turretValid) : 0;
        boolean holdValid = turretValid && !gamepad1.back && (manualTurret || referenceConfirmed);
        double encoderPower = turretHold.update(turretAngle, turretSpeed, jogPower, holdValid);
        turretStatus = !holdValid ? "DISABLED" : manualTurret ? "MANUAL JOG"
                : turretAimActive ? "WAYPOINT HOLD" : poseAimActive ? "POSE AIM" : "POSITION HOLD";
        turretMotor.setPower(CoordinateTurretControl.motorPower(turretAngle, encoderPower, -1));
        sendPanelsData(now, point, turretAngle, turretError, turretSpeed, turretAimActive);
        if (ramp) intake.toggleRamp();
        if (hold) intake.holdBalls();
        boolean ready = waypoint.ready() && referenceConfirmed && turretValid && !manualTurret;
        // A pose-shot volley is guarded by PoseShootingControl's own continuous checks instead.
        boolean poseVolley = poseShot.state() == PoseShootingControl.State.FIRING;
        if (volley.active() && !ready && !poseVolley) volley.cancelFeed("Cancelled: waypoint control unavailable");
        boolean fireCommand = waypoint.volleyTap(volleyButton, volley.active(), ready) || poseShot.fireEdge();
        if (waypoint.volleyTapRejected()) actionStatus = "Y ignored: wait for waypoint READY, release Y and tap again";
        double targetVelocity = poseShot.active() ? poseShot.flywheelTarget()
                : point == null ? 0 : point.velocityTicksPerSecond;
        volley.setWheelPrepared(poseShot.prepareWheel());
        launcher.SHOOTING_VELOCITY = targetVelocity;
        boolean reverse = gamepad1.b || gamepad1.right_bumper;
        volley.update(gamepad1.left_trigger > .1, gamepad1.right_trigger > .2, fireCommand,
                reverse && !manualTurret, gamepad1.back, targetVelocity);
        updateIndicators(ready || poseVolley);
        showTelemetry(pose, point, turretAngle, turretError, ready, reverse);
    }

    /** Keep plotting live error to the last selected target even after driver takeover. */
    private void sendPanelsData(double now, ShootingWaypoints.Point point, double turretAngle,
                                double turretError, double turretSpeed, boolean aimActive) {
        if (now < nextGraphTime) return;
        nextGraphTime = now + GRAPH_PERIOD_SECONDS;
        if (point != null) {
            addPanelsFinite("Turret error (deg)", turretError);
            addPanelsFinite("Turret target (deg)", turretCorrections.target(point));
        }
        addPanelsFinite("Turret angle (deg)", turretAngle);
        addPanelsFinite("Turret velocity (deg/s)", turretSpeed);
        addPanelsFinite("Turret motor power", turretMotor.getPower());
        panelsTelemetry.addData("Turret tolerance + (deg)", turretHold.toleranceDeg());
        panelsTelemetry.addData("Turret tolerance - (deg)", -turretHold.toleranceDeg());
        panelsTelemetry.addData("Turret aim active", aimActive ? 1 : 0);
        panelsTelemetry.addData("Turret target selected", point != null ? 1 : 0);
        panelsTelemetry.update();
    }

    private void addPanelsFinite(String name, double value) {
        if (Double.isFinite(value)) panelsTelemetry.addData(name, value);
    }

    private void beginWaypoint(Pose start, ShootingWaypoints.Point point) {
        try {
            WaypointDrive.begin(follower, start, point);
            actionStatus = "Selected waypoint " + point.id + "; direct Pedro route to recorded pose";
        } catch (RuntimeException ex) {
            releaseWaypoint("Waypoint path failed: " + ex.getMessage());
        }
    }

    private void releaseWaypoint(String reason) {
        waypoint.cancel(reason);
        volley.cancelFeed(reason);
        turretHold.reset((turretMotor.getCurrentPosition() - (double) zeroTicks)
                / CoordinateTurretControl.TICKS_PER_DEGREE);
        turretMotor.setPower(0);
        WaypointDrive.release(follower);
        actionStatus = reason;
    }

    private void manualDrive() {
        if (!Double.isFinite(follower.pose().heading())
                || !Float.isFinite(gamepad1.left_stick_y) || !Float.isFinite(gamepad1.left_stick_x)
                || !Float.isFinite(gamepad1.right_stick_x)) {
            follower.manual(0, 0, 0); follower.drivetrain.stop(); return;
        }
        DrivePowers powers = ManualDrive.fieldCentric(gamepad1.left_stick_y, gamepad1.left_stick_x,
                -gamepad1.right_stick_x, follower.pose().heading() - driverOffsetRad);
        follower.manual(powers);
        ManualDrive.driveOrHold(follower, powers);
    }

    private void updateIndicators(boolean ready) {
        led.setPosition(ready ? .50 : waypoint.active() || poseShot.active() ? .70 : 1.0);
        if (ready && launcher.flywheelAtSpeed()) {
            gamepad2.rumble(1, 1, Gamepad.RUMBLE_DURATION_CONTINUOUS); isRumbling = true;
        } else if (isRumbling) { gamepad2.stopRumble(); isRumbling = false; }
    }

    private void showTelemetry(Pose pose, ShootingWaypoints.Point point, double turretAngle,
                               double turretError, boolean ready, boolean reverse) {
        telemetry.addData("Pose shooting (GP1 D-pad UP)", poseShootingEnabled ? "ON" : "OFF - concrete waypoints only");
        if (poseShootingEnabled && experimentalModel)
            telemetry.addLine("*** EXPERIMENTAL UNVALIDATED MODEL - supervised testing only ***");
        if (poseShootingEnabled) {
        telemetry.addData("Pose shot (GP1 Y)", "%s | %s", poseShot.state(), poseShot.result());
        telemetry.addData("Pose model", modelText());
        if (poseShot.locked() != null)
            telemetry.addData("Pose lock d / turret / speed", "%.1f in / %.2f deg / %.0f",
                    poseShot.locked().distance, poseShot.locked().turretDeg, poseShot.locked().speed);
        if (poseShot.model() != null) {
            com.pedropathing.math.Pose p = pose;
            org.firstinspires.ftc.teamcode.methods.ShootingModel.Solution live =
                    poseShot.model().evaluate(p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("Pose shot here", live.ok() ? String.format(Locale.US, "OK d=%.1f in, speed %.0f",
                    live.distance, live.speed) : live.status + ": " + live.reason);
        }
        if (eventLogFailed) telemetry.addLine("WARNING: pose event log not writable");
        }
        telemetry.addData("Waypoint mode", waypoint.state());
        telemetry.addData("Waypoint state", waypoint.status());
        telemetry.addData("Last input", actionStatus);
        telemetry.addData("Reference confirmed", referenceConfirmed);
        telemetry.addData("Selected recorded waypoint", point == null ? "NONE" : point.id);
        telemetry.addData("Live X / Y / heading", "%.3f / %.3f / %.3f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        if (point != null) {
            telemetry.addData("Recorded X / Y / heading", "%.3f / %.3f / %.3f", point.x, point.y, point.headingDeg);
            telemetry.addData("Position / heading error", "%.3f in / %.3f deg", waypoint.positionError(), waypoint.headingError());
            telemetry.addData("Effective turret / live / error", "%.3f / %.3f / %.3f deg", turretCorrections.target(point), turretAngle, turretError);
            telemetry.addData("Turret correction this run", "%.3f deg", turretCorrections.target(point) - point.turretDeg);
            telemetry.addData("Recorded flywheel target", point.velocityTicksPerSecond);
        }
        telemetry.addData("Turret correction pending", turretCorrections.pending());
        telemetry.addData("Turret controller / zero", "%s / %d", turretStatus, zeroTicks);
        telemetry.addData("Turret hold target / tolerance", "%.3f / %.2f deg", turretHold.targetDeg(), turretHold.toleranceDeg());
        telemetry.addData("Turret KP / KD / min", "%.3f / %.4f / %.3f",
                TurretHoldControl.DEFAULT.kp, TurretHoldControl.DEFAULT.kd, TurretHoldControl.DEFAULT.minimumPower);
        telemetry.addData("READY for Y volley", ready);
        telemetry.addData("Flywheel enabled / measured", "%s / %.1f ticks/s", volley.wheelEnabled(), launcher.getMeasuredVelocity());
        telemetry.addData("Flywheel POSITION200 / fast / control", "%.1f / %.1f / %.1f ticks/s",
                launcher.getMeasuredVelocity(), launcher.getFastVelocity(), launcher.getControlVelocity());
        telemetry.addData("Volley active / contacts / feed", "%s / %d / %s", volley.active(), volley.shots(), shooting.state());
        telemetry.addData("Last volley", volley.outcome());
        telemetry.addData("Ramp / reverse", "%s / %s", intake.getRampState(), reverse);
        telemetry.addData("Ramp trim (GP2 UP/DOWN)", "%+.3f", intake.getRampTrim());
        telemetry.addLine("RED SCORING only: twelve recorded solutions, no vision or coordinate aiming");
        telemetry.addLine("GP1 LB: nearest waypoint + hold | D-pad LEFT/RIGHT: turret | sticks or B: manual");
        telemetry.addLine("GP1 D-pad UP: toggle pose shooting");
        if (poseShootingEnabled)
            telemetry.addLine("GP1 Y: pose shot here (hold, aim, volley); Y again, sticks, B, BACK, RB, LB, D-pad, LT/RT cancel");
        telemetry.addLine("GP1 LT: intake | RT: transfer | BACK: stop all | B/RB: reverse | GP2 Y: volley");
        telemetry.addLine("GP1 A: ramp | X: hold balls | GP2 UP/DOWN: ramp trim");
        telemetry.update();
    }

    private String modelText() {
        if (shootingModel == null) return "not loaded";
        if (experimentalModel) return shootingModel.ok()
                ? "EXPERIMENTAL (no validated model) " + shootingModel.model.fingerprint() + ", Dec 11 waypoints"
                : "UNAVAILABLE - " + shootingModel.describe();
        if (!shootingModel.validated()) return "UNAVAILABLE - " + shootingModel.describe();
        return String.format(Locale.US, "v%d VALIDATED %s from %s", shootingModel.version(),
                shootingModel.model.fingerprint(), shootingModel.source);
    }

    /** Pose-shot transitions to /sdcard/FIRST/shooting-model/teleop-events.csv; never stops the OpMode. */
    private void logPoseEvents() {
        for (String event : poseShot.drainEvents()) {
            if (eventLogFailed) continue;
            try {
                eventStore.appendLine("teleop-events.csv", "utc_ms,session,model,t,state,event",
                        System.currentTimeMillis() + "," + sessionId + ","
                                + (poseShot.model() == null ? "none" : poseShot.model().fingerprint()) + "," + event);
            } catch (Exception e) {
                eventLogFailed = true;
            }
        }
    }

    private static boolean finitePose(Pose pose) {
        return pose != null && Double.isFinite(pose.x()) && Double.isFinite(pose.y()) && Double.isFinite(pose.heading());
    }

    @Override public void stop() {
        turretCorrections.clear();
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
        gamepad2.stopRumble();
    }
}
