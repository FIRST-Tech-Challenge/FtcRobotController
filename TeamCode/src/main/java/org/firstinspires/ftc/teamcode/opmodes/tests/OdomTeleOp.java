package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import android.media.AudioAttributes;
import android.media.SoundPool;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.teamcode.R;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

/**
 * ODOM TELEOP  = FlightPathTesting + Pinpoint field odometry.
 *
 * ALLIANCE: pick during INIT with gamepad1  B = RED, X = BLUE (default DEFAULT_ALLIANCE).
 *
 * GAMEPAD 1 (driver)
 *   sticks ............ drive (with drive assist: unwanted drift is cancelled, speed tracks the stick)
 *   right trigger ..... limelight auto-aim + launch (hold)            [unchanged]
 *   X / L-trigger / dpad up,down / bumpers ... launcher, feeder, intake [unchanged]
 *   BACK (hold 0.5 s) . ODOMETRY CORNER RESET (robot flush in a corner)
 *   DPAD LEFT ......... drive assist on/off; also clears a "fell back to manual" latch
 * GAMEPAD 2 (operator)
 *   A / B ............. flower motor forward / reverse                [unchanged]
 *   BACK .............. auto-nav ENABLE / DISABLE
 *   RIGHT BUMPER (hold) flower -> collect -> go shoot (repeats while held)
 *   LEFT BUMPER (hold)  go shoot only
 *   DPAD UP / DOWN / LEFT  shoot at SCORING cell / AUDIENCE cell / AUTO (by field half)
 *   Releasing the bumper, or pushing a driver stick hard, cancels instantly.
 *
 * RIGHT LED = odometry status
 *   GREEN solid  healthy            CYAN  auto-nav running      YELLOW  drift detected, compensating
 *   BLUE solid   auto-nav/assist OFF   ORANGE blink  needs corner reset
 *   RED blink    drift could not be fixed -> manual     RED solid  Pinpoint fault
 *   VIOLET       corner reset hold in progress          WHITE  reset done
 * LEFT LED = ball count (unchanged)
 */
@Config
@TeleOp(name = "Odom TeleOp", group = "Odom")
public class OdomTeleOp extends LinearOpMode {

    public static final int ALLIANCE_RED = 1;
    public static final int ALLIANCE_BLUE = 2;
    public static int DEFAULT_ALLIANCE = ALLIANCE_RED;

    // ---- carried over from FlightPathTesting (same defaults) ----
    public static PIDFCoefficients Pidf = new PIDFCoefficients(35, 1, 2.5, 13);
    public static double vel = 1880;
    public static double LAUNCH_VELOCITY_TOLERANCE = 41;
    public static double intakePower = -0.8;
    public static double transferPower = 0.7;
    public static double turnspeed = 0.8;
    public static double LAUNCH_INTAKE_SPEED = 0.7;   // unused in the original too
    public static double flowerToggle = 0.3;
    public static int CORRECT_READINGS_BEFORE_SHOOT = 1;
    public static double AXIAL_TARGET_INCHES = 63.5;
    public static double AXIAL_P = 0.06;
    public static double AXIAL_I = 0.0;
    public static double AXIAL_D = 0.0;
    public static double AXIAL_F = 0.0;
    public static double MAX_AUTO_AXIAL = 0.30;
    public static double AXIAL_ERROR_TOL = 2;
    public static double YAW_ERROR_TOL = 2;
    public static double yawGain = 0.03;
    public static double rotationVelocityGain = 0.08;
    public static double maxAutoYaw = 0.30;
    public static double DRIVESMOOTHFACTOR = 0.0;
    public static double BALL_0_TO_1 = 450;
    public static double BALL_1_TO_2 = 1100;
    public static double BALL_2_TO_3 = 1700;
    public static double BALL_3_TO_4 = 2150;
    public static double BALL_HYSTERESIS = 50;
    public static double CURRENT_SMOOTHING = 0.3;
    public static final int pythonPipeline = 3;
    public static final double maxStalenessMs = 150;

    private static final String[] CLUSTERS = OdomLib.Field.CLUSTER_NAMES;

    // LED colours (goBILDA servo positions) - same values as FlightPathTesting
    private static final double LED_OFF = 0.000;
    private static final double LED_RED = 0.28;
    private static final double LED_ORANGE = 0.32;
    private static final double LED_YELLOW = 0.35;
    private static final double LED_GREEN = 0.500;
    private static final double LED_CYAN = 0.555;
    private static final double LED_BLUE = 0.611;
    private static final double LED_VIOLET = 0.722;
    private static final double LED_WHITE = 1.000;

    private enum NavState {IDLE, FLOWER_APPROACH, FLOWER_DOCK, FLOWER_COLLECT, FLOWER_RETRACT, SHOOT_TRAVEL, SHOOT_AIM}

    private enum LaunchBlockReason {
        READY("READY"),
        AUTO_AIM_OFF("AUTO AIM OFF"),
        NO_TARGET_DETECTED("NO TARGET DETECTED"),
        YAW_NOT_ALIGNED("YAW NOT ALIGNED"),
        AXIAL_NOT_ALIGNED("AXIAL NOT ALIGNED"),
        LAUNCHER_SPINNING_UP("LAUNCHER SPINNING UP"),
        INCORRECT_TARGET("INCORRECT TARGET");

        public final String label;

        LaunchBlockReason(String label) {
            this.label = label;
        }

        @Override
        public String toString() {
            return label;
        }
    }

    // ---- hardware ----
    private DcMotor FL, BL, FR, BR;
    private DcMotorEx launcher, intake, transfer, flower;
    private Servo feeder, limelightServo, lightRight, lightLeft;
    private GoBildaPinpointDriver pinpoint;
    private Limelight3A limelight;
    private FtcDashboard dashboard;

    // ---- odometry ----
    private OdomLib.Tracker tracker;
    private final OdomLib.Assist assist = new OdomLib.Assist();
    private final OdomLib.Follower follower = new OdomLib.Follower();
    private OdomLib.LimelightTilt tilt;
    private final OdomLib.LLData ll = new OdomLib.LLData();

    private VoltageSensor batterySensor;

    private SoundPool soundPool;
    private int lowBatterySound;

    private boolean lowBatteryAlertPlayed = false;

    public static double LOW_BATTERY_VOLTAGE = 10.0;

    // ---- state ----
    private int alliance = ALLIANCE_RED;
    private final ElapsedTime runtime = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime navTimer = new ElapsedTime();
    private double dt = 0.02, now = 0, lastPacket = 0;

    private boolean launcherActive = true, intakeActive = false, AUTOLAUNCH = false;
    private boolean targetFound = false, axialAligned = false, yawAligned = false, launcherReady = false, aimLocked = false;
    private int selectedCluster = -1, goodReadings = 0;
    private double aimYaw = 0, aimAxial = 0, llTy = 0, yawError = 0, axialError = 0;
    private double aimAxialCmd = 0, aimYawCmd = 0;
    private boolean aimCmdActive = false;
    private double axialIntegral = 0, previousAxialError = 0, previousAxialTime = 0;
    private LaunchBlockReason launchBlockReason = LaunchBlockReason.AUTO_AIM_OFF;

    private int ballCount = 0;
    private double transferCurrent = 0, filteredTransferCurrent = 0;
    private boolean currentInitialized = false;

    private boolean autoNavEnabled = true;
    private NavState navState = NavState.IDLE;
    private boolean navCmdValid = false, navAimRequested = false, tiltSearch = false, navCycleMode = true, navNeedRelease = false;
    private double navAx, navLat, navYaw, flowerAutoPower = 0, shootFeedStart = -1;
    private int navFlower = -1, navCluster = -1, llOverrideCount = 0, cellPref = 0; // 0 auto, 1 scoring, 2 audience
    private boolean farHalf = true, llOverrode = false;
    private String navStatus = "READY";

    private double backHold = 0, flashUntil = 0;
    private boolean resetLatched = false;
    // One entry for each flower: F0, F1, F2, F3.
    private final boolean[] flowerVisited = new boolean[4];

    private static final double ODOM_RESET_HOLD_SECONDS = 1.0;

    private boolean odomResetTriggered = false;
    private double odomResetStartTime = -1;

    private final OdomLib.Btn bX1 = new OdomLib.Btn(), bRB1 = new OdomLib.Btn(), bDL1 = new OdomLib.Btn(),
            bBack2 = new OdomLib.Btn(), bUp2 = new OdomLib.Btn(), bDown2 = new OdomLib.Btn(), bLeft2 = new OdomLib.Btn();

    @Override
    public void runOpMode() {
        dashboard = FtcDashboard.getInstance();
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        initRobot();

        alliance = DEFAULT_ALLIANCE;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.b) alliance = ALLIANCE_RED;
            if (gamepad1.x) alliance = ALLIANCE_BLUE;
            tracker.update(0.02);
            telemetry.addLine("<b>ALLIANCE: " + allianceName() + "</b>   (gamepad1  B = red, X = blue)");
            telemetry.addLine("Odom: " + tracker.faultText + "   referenced: " + tracker.referenced);
            telemetry.addLine("Pose " + fmt("x %.1f  y %.1f  h %.0f", tracker.x, tracker.y, Math.toDegrees(tracker.h)));
            telemetry.addLine("Push the robot flush into a corner and hold gamepad1 BACK to set odometry.");
            telemetry.update();
            lightRight.setPosition(alliance == ALLIANCE_RED ? LED_RED : LED_BLUE);
            sleep(20);
        }
        if (isStopRequested()) return;

        runtime.reset();
        loopTimer.reset();
        for (int i = 0; i < flowerVisited.length; i++) {
            flowerVisited[i] = false;
        }
        bX1.prime(gamepad1.x);
        bRB1.prime(gamepad1.right_bumper);
        bDL1.prime(gamepad1.dpad_left);
        bBack2.prime(gamepad2.back);
        bUp2.prime(gamepad2.dpad_up);
        bDown2.prime(gamepad2.dpad_down);
        bLeft2.prime(gamepad2.dpad_left);

        while (opModeIsActive()) {
            dt = OdomLib.clamp(loopTimer.seconds(), 0.001, 0.1);
            loopTimer.reset();
            now = runtime.seconds();

            tracker.update(dt);
            readLimelight();
            handleOdomInputs();
            handleEmergencyOdomReset();
            updateNav();
            launcherAndIntake();
            drive();
            tilt.update(targetFound, llTy, tiltSearch, now);
            updateBallCount();
            updateLimelightHUD();
            updateLEDS();
            updateTelemetry();
        }

        limelight.stop();
        dashboard.stopCameraStream();
    }

    // =========================================================
    // INIT
    // =========================================================
    private void initRobot() {
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        flower = hardwareMap.get(DcMotorEx.class, "flower");

        FL = hardwareMap.get(DcMotor.class, "FL");
        BL = hardwareMap.get(DcMotor.class, "BL");
        FR = hardwareMap.get(DcMotor.class, "FR");
        BR = hardwareMap.get(DcMotor.class, "BR");

        feeder = hardwareMap.get(Servo.class, "feeder");
        limelightServo = hardwareMap.get(Servo.class, "limelightservo");
        lightLeft = hardwareMap.get(Servo.class, "lightLeft");
        lightRight = hardwareMap.get(Servo.class, "lightRight");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        launcher.setDirection(DcMotor.Direction.REVERSE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, Pidf);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        FL.setDirection(DcMotor.Direction.REVERSE);
        BL.setDirection(DcMotor.Direction.REVERSE);
        FR.setDirection(DcMotor.Direction.FORWARD);
        BR.setDirection(DcMotor.Direction.FORWARD);
        FL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flower.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        tracker = new OdomLib.Tracker(pinpoint);
        tracker.configure();   // encoder resolution (+ offsets / directions from OdomConfig), then pinpoint.update()

        tilt = new OdomLib.LimelightTilt(limelightServo);
        limelightServo.setPosition(0.15);

        feeder.setPosition(0.04);

        batterySensor = hardwareMap.voltageSensor.iterator().next();

        AudioAttributes audioAttributes = new AudioAttributes.Builder()
                .setUsage(AudioAttributes.USAGE_GAME)
                .setContentType(AudioAttributes.CONTENT_TYPE_SONIFICATION)
                .build();

        soundPool = new SoundPool.Builder()
                .setMaxStreams(1)
                .setAudioAttributes(audioAttributes)
                .build();

// Put your sound file in TeamCode/src/main/res/raw/low_battery.wav
        lowBatterySound = soundPool.load(
                hardwareMap.appContext,R.raw.low_battery,
                1
        );

        limelight.pipelineSwitch(pythonPipeline);
        limelight.start();
        dashboard.startCameraStream(limelight, 10);
    }

    // =========================================================
    // LIMELIGHT
    // =========================================================
    private boolean clusterAllowed(int cluster) {
        if (alliance == ALLIANCE_RED) return cluster == 0 || cluster == 1;
        return cluster == 2 || cluster == 3;
    }

    private void readLimelight() {
        targetFound = false;
        selectedCluster = -1;
        aimYaw = 0;
        aimAxial = 0;
        llTy = 0;
        OdomLib.readLL(limelight, ll, maxStalenessMs);
        if (!ll.valid) {
            launchBlockReason = LaunchBlockReason.NO_TARGET_DETECTED;
            return;
        }
        if (ll.cluster < 0 || ll.cluster > 3 || !clusterAllowed(ll.cluster)) {
            launchBlockReason = LaunchBlockReason.INCORRECT_TARGET;
            return;
        }
        selectedCluster = ll.cluster;
        targetFound = true;
        aimYaw = ll.tx;
        aimAxial = ll.rangeIn;
        llTy = ll.ty;
    }

    private void resetAimPid() {
        axialIntegral = 0;
        previousAxialError = 0;
        previousAxialTime = 0;
    }

    private void autoAim(boolean requested) {
        axialAligned = false;
        yawAligned = false;
        aimLocked = false;
        aimCmdActive = false;
        aimAxialCmd = 0;
        aimYawCmd = 0;
        yawError = 0;
        axialError = 0;
        launcherReady = Math.abs(launcher.getVelocity() - vel) <= LAUNCH_VELOCITY_TOLERANCE;

        if (targetFound) {
            yawError = aimYaw;
            axialError = aimAxial - AXIAL_TARGET_INCHES;
            yawAligned = Math.abs(yawError) <= YAW_ERROR_TOL;
            axialAligned = Math.abs(axialError) <= AXIAL_ERROR_TOL;
        }

        if (!requested) {
            goodReadings = 0;
            AUTOLAUNCH = false;
            resetAimPid();
            if (targetFound) launchBlockReason = LaunchBlockReason.AUTO_AIM_OFF;
            return;
        }
        if (!targetFound) {
            goodReadings = 0;
            resetAimPid();
            return;
        }

        double angularVelocity = tracker.w; // rad/s, CCW +, unfiltered like the original
        double autoYaw = -yawError * yawGain - angularVelocity * rotationVelocityGain;
        autoYaw = OdomLib.clamp(autoYaw, -maxAutoYaw, maxAutoYaw);

        double t = runtime.seconds();
        double pdt = t - previousAxialTime;
        double autoAxial = axialError * AXIAL_P;
        if (previousAxialTime != 0 && pdt > 0 && pdt < 0.1) {
            axialIntegral += axialError * pdt;
            autoAxial += axialIntegral * AXIAL_I;
            autoAxial += ((axialError - previousAxialError) / pdt) * AXIAL_D;
        }
        autoAxial += Math.signum(axialError) * AXIAL_F;
        autoAxial = OdomLib.clamp(autoAxial, -MAX_AUTO_AXIAL, MAX_AUTO_AXIAL);
        previousAxialError = axialError;
        previousAxialTime = t;

        aimAxialCmd = autoAxial;
        aimYawCmd = -autoYaw;
        aimCmdActive = true;

        if (!yawAligned) {
            launchBlockReason = LaunchBlockReason.YAW_NOT_ALIGNED;
            goodReadings = 0;
        } else if (!axialAligned) {
            launchBlockReason = LaunchBlockReason.AXIAL_NOT_ALIGNED;
            goodReadings = 0;
        } else if (!launcherReady) {
            launchBlockReason = LaunchBlockReason.LAUNCHER_SPINNING_UP;
            goodReadings = Math.max(0, goodReadings - 1);
            aimAxialCmd = 0;
            aimYawCmd = 0;
        } else {
            launchBlockReason = LaunchBlockReason.READY;
            aimLocked = true;
            goodReadings++;
            if (goodReadings >= CORRECT_READINGS_BEFORE_SHOOT) {
                AUTOLAUNCH = true;
            }
            aimAxialCmd = 0;
            aimYawCmd = 0;
        }
    }

    // =========================================================
    // ODOMETRY INPUTS  (corner reset, assist toggle, nav enable, cell preference)
    // =========================================================
    private void handleOdomInputs() {
        if (gamepad1.back) {
            backHold += dt;
            if (backHold >= OdomConfig.CORNER_RESET_HOLD_S && !resetLatched) {
                doCornerReset();
                resetLatched = true;
                flashUntil = now + 0.7;
            }
        } else {
            backHold = 0;
            resetLatched = false;
        }

        if (bDL1.hit(gamepad1.dpad_left)) {
            if (assist.fallback) {
                assist.clearFallback();
                assist.enabled = true;
            } else {
                assist.enabled = !assist.enabled;
            }
        }
        if (bBack2.hit(gamepad2.back)) autoNavEnabled = !autoNavEnabled;
        if (bUp2.hit(gamepad2.dpad_up)) cellPref = 1;
        if (bDown2.hit(gamepad2.dpad_down)) cellPref = 2;
        if (bLeft2.hit(gamepad2.dpad_left)) cellPref = 0;

        if (tracker.y > 3) farHalf = true;
        else if (tracker.y < -3) farHalf = false;
    }

    private void doCornerReset() {
        boolean isRed = alliance == ALLIANCE_RED; // Use your existing alliance variable here.

        double resetX = isRed
                ? OdomConfig.RESET_RED_X_IN
                : OdomConfig.RESET_BLUE_X_IN;

        double resetY = isRed
                ? OdomConfig.RESET_RED_Y_IN
                : OdomConfig.RESET_BLUE_Y_IN;

        double resetHeading = isRed
                ? OdomConfig.RESET_RED_HEADING_DEG
                : OdomConfig.RESET_BLUE_HEADING_DEG;

        tracker.setPose(
                resetX,
                resetY,
                Math.toRadians(resetHeading)
        );

        tracker.referenced = true;
        tracker.refText = "";

        assist.driftTimer = 0;
    }

    // =========================================================
    // AUTO NAV  (flower -> collect -> shoot)
    // =========================================================
    private int chooseCluster() {
        boolean far = cellPref == 1 || (cellPref == 0 && farHalf);
        if (cellPref == 2) far = false;
        if (alliance == ALLIANCE_RED) return far ? 0 : 1;
        return far ? 2 : 3;
    }

    private void useFollower() {
        navCmdValid = true;
        navAx = follower.cmdAx;
        navLat = follower.cmdLat;
        navYaw = follower.cmdYaw;
    }

    private void cancelNav(String why) {
        navState = NavState.IDLE;
        follower.clear();
        navStatus = "CANCELLED: " + why;
        if (!"RELEASED".equals(why)) navNeedRelease = true;
    }

    private void beginFlowerLeg() {
        navFlower = chooseNextFlower();

        if (navFlower < 0) {
            cancelNav("ALL FLOWERS COLLECTED");
            return;
        }

        OdomLib.Pose p = OdomLib.Targets.flower(
                navFlower,
                OdomConfig.FLOWER_APPROACH_DIST_IN
        );

        follower.start(tracker.pose(), p.x, p.y, p.h, true, 0);
        navState = NavState.FLOWER_APPROACH;
        navTimer.reset();
        intakeActive = true;
    }

    private int chooseNextFlower() {
        int bestFlower = -1;
        double bestDistance = Double.POSITIVE_INFINITY;

        for (int i = 0; i < 4; i++) {
            if (flowerVisited[i] || !OdomConfig.flowerEnabled(i)) {
                continue;
            }

            OdomLib.Pose flowerPose = OdomLib.Targets.flower(
                    i,
                    OdomConfig.FLOWER_APPROACH_DIST_IN
            );

            double dx = flowerPose.x - tracker.x;
            double dy = flowerPose.y - tracker.y;
            double distance = Math.hypot(dx, dy);

            if (distance < bestDistance) {
                bestDistance = distance;
                bestFlower = i;
            }
        }

        return bestFlower;
    }

    private void beginShootLeg() {
        navCluster = chooseCluster();
        OdomLib.Pose s = OdomLib.Targets.shoot(navCluster);
        follower.start(tracker.pose(), s.x, s.y, s.h, true, 0);
        navState = NavState.SHOOT_TRAVEL;
        navTimer.reset();
        llOverrideCount = 0;
        llOverrode = false;
        shootFeedStart = -1;
        intakeActive = true;
        launcherActive = true;
    }

    private void updateNav() {
        navCmdValid = false;
        navAimRequested = false;
        tiltSearch = false;
        flowerAutoPower = 0;

        boolean rb = gamepad1.right_trigger >= 0.5;
        boolean lb = gamepad1.left_bumper;
        boolean want = rb || lb;
        if (!want) navNeedRelease = false;
        boolean odomOk = tracker.ok();
        boolean stickOverride = Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y) > OdomConfig.NAV_STICK_OVERRIDE
                || Math.abs(gamepad1.right_stick_x) > OdomConfig.NAV_STICK_OVERRIDE;

        if (navState != NavState.IDLE) {
            String why = null;
            if (!want) why = "RELEASED";
            else if (!autoNavEnabled) why = "DISABLED BY P2";
            else if (!odomOk) why = "ODOMETRY LOST";
            else if (stickOverride) why = "DRIVER OVERRIDE";
            if (why != null) {
                cancelNav(why);
                return;
            }
        }

        double t = navTimer.seconds();
        switch (navState) {
            case IDLE:
                if (!autoNavEnabled) navStatus = "DISABLED (P2 BACK)";
                else if (tracker.fault) navStatus = "ODOM FAULT: " + tracker.faultText;
                else if (!tracker.referenced) navStatus = "NEEDS CORNER RESET (" + tracker.refText + ")";
                else if (navNeedRelease) navStatus = "RELEASE BUTTON";
                else navStatus = "READY";
                if (want && autoNavEnabled && odomOk && !navNeedRelease) {
                    navCycleMode = lb;

                    if (navCycleMode) {
                        beginFlowerLeg();
                    } else {
                        beginShootLeg();
                    }
                }
                break;

            case FLOWER_APPROACH: {
                boolean done = follower.update(tracker);
                useFollower();
                navStatus = "FLOWER " + navFlower + ": approach";
                if (t > OdomConfig.NAV_LEG_TIMEOUT_S) {
                    cancelNav("TIMEOUT");
                } else if (done) {
                    OdomLib.Pose d = OdomLib.Targets.flower(navFlower, OdomConfig.FLOWER_DOCK_DIST_IN);
                    follower.start(tracker.pose(), d.x, d.y, d.h, false, OdomConfig.DOCK_SPEED_INPS);
                    navState = NavState.FLOWER_DOCK;
                    navTimer.reset();
                }
                break;
            }
            case FLOWER_DOCK: {
                boolean done = follower.update(tracker);
                useFollower();
                navStatus = "FLOWER " + navFlower + ": dock";
                if (done || t > OdomConfig.DOCK_TIMEOUT_S) {
                    navState = NavState.FLOWER_COLLECT;
                    navTimer.reset();
                }
                break;
            }
            case FLOWER_COLLECT: {
                follower.update(tracker);
                useFollower();
                flowerAutoPower = OdomConfig.FLOWER_COLLECT_POWER;
                navStatus = "FLOWER " + navFlower + ": collecting";
                if (t >= OdomConfig.FLOWER_COLLECT_S) {
                    flowerVisited[navFlower] = true;

                    OdomLib.Pose a = OdomLib.Targets.flower(
                            navFlower,
                            OdomConfig.FLOWER_APPROACH_DIST_IN
                    );

                    follower.start(
                            tracker.pose(),
                            a.x,
                            a.y,
                            a.h,
                            false,
                            OdomConfig.DOCK_SPEED_INPS
                    );

                    navState = NavState.FLOWER_RETRACT;
                    navTimer.reset();
                }
                break;
            }
            case FLOWER_RETRACT: {
                boolean done = follower.update(tracker);
                useFollower();
                flowerAutoPower = t < OdomConfig.FLOWER_RETRACT_S ? -OdomConfig.FLOWER_COLLECT_POWER : 0;
                navStatus = "FLOWER " + navFlower + ": backing out";
                if ((done && t >= OdomConfig.FLOWER_RETRACT_S) || t > OdomConfig.DOCK_TIMEOUT_S + OdomConfig.FLOWER_RETRACT_S) {
                    beginShootLeg();
                }
                break;
            }
            case SHOOT_TRAVEL: {
                boolean done = follower.update(tracker);
                useFollower();
                tiltSearch = true;
                navStatus = "SHOOT " + CLUSTERS[navCluster] + ": travel " + fmt("%.0f in", follower.distToGoal);
                if (targetFound && follower.distToGoal < OdomConfig.LL_OVERRIDE_MAX_DIST_IN) llOverrideCount++;
                else llOverrideCount = 0;
                if (t > OdomConfig.NAV_LEG_TIMEOUT_S) {
                    cancelNav("TIMEOUT");
                } else if (done || llOverrideCount >= OdomConfig.LL_OVERRIDE_FRAMES) {
                    llOverrode = !done;
                    navState = NavState.SHOOT_AIM;
                    navTimer.reset();
                }
                break;
            }
            case SHOOT_AIM: {
                navAimRequested = true;
                tiltSearch = true;
                follower.update(tracker); // holds the spot until the limelight has a target
                useFollower();
                navStatus = "SHOOT: aiming" + (llOverrode ? " (LIMELIGHT OVERRIDE)" : "");
                if (AUTOLAUNCH && shootFeedStart < 0) shootFeedStart = now;
                if (shootFeedStart >= 0) {
                    double e = now - shootFeedStart;
                    if (e >= OdomConfig.SHOOT_FEED_TIME_S || (ballCount == 0 && e > 0.8)) {
                        if (navCycleMode && OdomConfig.AUTO_REPEAT && rb) {
                            beginFlowerLeg();
                        } else {
                            navState = NavState.IDLE;
                            follower.clear();
                            navNeedRelease = true;
                            navStatus = "DONE";
                        }
                    }
                } else if (t > OdomConfig.SHOOT_AIM_TIMEOUT_S) {
                    cancelNav("AIM TIMEOUT");
                }
                break;
            }
        }
    }

    // =========================================================
    // LAUNCHER / INTAKE / FLOWER  (as before)
    // =========================================================
    private void launcherAndIntake() {
        // Update PIDF continuously to allow Dashboard tuning.
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, Pidf);

        // X = toggle launcher
        if (bX1.hit(gamepad1.x)) launcherActive = !launcherActive;
        launcher.setVelocity(launcherActive ? vel : 0);

        if (gamepad2.right_trigger >= 0.7) {
            launcher.setVelocity(-vel);
        }

        // Left trigger = retract feeder (launch), otherwise extend. D-pad = fine adjustment.
        if ((gamepad1.left_trigger >= 0.3) || AUTOLAUNCH) {
            feeder.setPosition(0.04);
        } else {
            feeder.setPosition(0.3);
        }
        if (gamepad1.dpad_down) feeder.setPosition(Math.max(feeder.getPosition() - 0.01, 0));
        if (gamepad1.dpad_up) feeder.setPosition(Math.min(feeder.getPosition() + 0.01, 1));

        // Right bumper = toggle intake
        if (bRB1.hit(gamepad1.right_bumper)) intakeActive = !intakeActive;
        if (intakeActive) {
            intake.setPower(intakePower);
            transfer.setPower(transferPower);
        } else {
            intake.setPower(0);
            transfer.setPower(0);
        }
        if (gamepad1.left_bumper || gamepad2.left_bumper) intake.setPower(-intakePower);

        // Flower: manual (gamepad2 A/B) wins, otherwise the auto-cycle may drive it.
        if (gamepad2.a) flower.setPower(flowerToggle);
        else if (gamepad2.b) flower.setPower(-flowerToggle);
        else flower.setPower(flowerAutoPower);
    }

    // =========================================================
    // DRIVE
    // =========================================================
    private void drive() {
        double mAx = -gamepad1.left_stick_y;
        double mLat = gamepad1.left_stick_x;
        double mYaw = turnspeed * gamepad1.right_stick_x;

        autoAim(navAimRequested);

        boolean manual = false;
        if (aimCmdActive) {
            assist.passthrough(aimAxialCmd, mLat, aimYawCmd, dt); // keeps the existing aim tuning exactly as it was
        } else if (navCmdValid) {
            assist.apply(tracker, navAx, navLat, navYaw, false, dt);
        } else {
            manual = true;
            assist.apply(tracker, mAx, mLat, mYaw, true, dt);
        }

        double[] p = OdomLib.mix(assist.out[0], assist.out[1], assist.out[2], OdomConfig.NORMALIZE_DRIVE_POWERS);
        if (manual) {
            p[0] += FL.getPower() * DRIVESMOOTHFACTOR;
            p[1] += FR.getPower() * DRIVESMOOTHFACTOR;
            p[2] += BL.getPower() * DRIVESMOOTHFACTOR;
            p[3] += BR.getPower() * DRIVESMOOTHFACTOR;
        }
        FL.setPower(p[0]);
        FR.setPower(p[1]);
        BL.setPower(p[2]);
        BR.setPower(p[3]);
    }

    // =========================================================
    // BALLS / HUD / LEDS
    // =========================================================
    private void updateBallCount() {
        // Don't update the count when the transfer is stopped.
        if (transfer.getPower() <= 0.05) return;

        transferCurrent = transfer.getCurrent(CurrentUnit.MILLIAMPS);
        if (!currentInitialized) {
            filteredTransferCurrent = transferCurrent;
            currentInitialized = true;
        } else {
            filteredTransferCurrent = CURRENT_SMOOTHING * transferCurrent
                    + (1 - CURRENT_SMOOTHING) * filteredTransferCurrent;
        }

        double[] up = {BALL_0_TO_1, BALL_1_TO_2, BALL_2_TO_3, BALL_3_TO_4};
        while (ballCount < 4 && filteredTransferCurrent >= up[ballCount]) ballCount++;
        while (ballCount > 0 && filteredTransferCurrent < up[ballCount - 1] - BALL_HYSTERESIS) ballCount--;
    }

    private void updateLimelightHUD() {
        // Bit flags: 1 = auto aim active, 2 = target locked, 4 = robot connected
        int flags = 4;
        if (gamepad1.right_trigger >= 0.5 || navAimRequested) flags |= 1;
        if (aimLocked) flags |= 2;

        // Pinpoint reports FIELD-frame velocity; the HUD gets robot-frame m/s (forward +, left +).
        double forwardVelocity = tracker.fwdVel * 0.0254;
        double sidewaysVelocity = tracker.leftVel * 0.0254;

        limelight.updatePythonInputs(new double[]{
                Math.toDegrees(tracker.h),                  // [0] Heading
                launcher.getVelocity(),                     // [1] Launcher velocity
                vel,                                        // [2] Launcher target
                Math.toDegrees(tracker.omega),              // [3] Yaw velocity
                flags,                                      // [4] Status flags
                forwardVelocity,                            // [5] Forward velocity
                sidewaysVelocity,                           // [6] Sideways velocity
                alliance,                                   // [7] Alliance
                Math.min(4, Math.max(0, ballCount))         // [8] Ball count
        });
    }

    private double blink(double rate) {
        return (((int) (now * rate * 2)) % 2 == 0) ? 1 : 0;
    }

    private double odomLed() {
        boolean on = blink(OdomConfig.LED_BLINK_HZ) > 0;
        if (now < flashUntil) return LED_WHITE;
        if (backHold > 0.05) return LED_VIOLET;
        if (tracker.fault) return LED_RED;
        if (assist.fallback) return on ? LED_RED : LED_OFF;
        if (!tracker.referenced) return on ? LED_ORANGE : LED_OFF;
        if (navState != NavState.IDLE) return LED_CYAN;
        if (assist.driftConfirmed) return LED_YELLOW;
        if (!autoNavEnabled || !assist.enabled) return LED_BLUE;
        return LED_GREEN;
    }

    private void updateLEDS() {
        // LEFT LED = ball count (same colours as before). RIGHT LED = odometry status.
        if (ballCount == 0) lightLeft.setPosition(LED_OFF);
        else if (ballCount == 1) lightLeft.setPosition(LED_RED);
        else if (ballCount == 2) lightLeft.setPosition(LED_ORANGE);
        else if (ballCount == 3) lightLeft.setPosition(LED_YELLOW);
        else {
            lightLeft.setPosition(LED_GREEN);
            intake.setPower(-intakePower);
        }
        lightRight.setPosition(odomLed());
    }

    // =========================================================
    // TELEMETRY  (driver station HTML view + dashboard packet with field overlay)
    // =========================================================
    private String allianceName() {
        return alliance == ALLIANCE_RED ? "RED" : "BLUE";
    }

    private static String fmt(String f, Object... a) {
        return String.format(Locale.US, f, a);
    }

    private static String col(String color, String text) {
        return "<font color='" + color + "'>" + text + "</font>";
    }

    private String odomBadge() {
        if (tracker.fault) return col("#FF4040", "<b>FAULT " + tracker.faultText + "</b>");
        if (!tracker.referenced) return col("#FFA040", "<b>UNREFERENCED: " + tracker.refText + "</b>");
        return col("#40E040", "<b>OK</b>");
    }

    private String assistBadge() {
        if (assist.fallback) return col("#FF4040", "<b>MANUAL (fell back: " + assist.fallbackText + ")</b>  dpad-left to retry");
        if (!assist.enabled) return col("#6090FF", "<b>OFF</b>");
        if (assist.driftConfirmed) return col("#FFE040", "<b>DRIFT " + assist.driftAxis + " compensating</b>");
        return col("#40E040", assist.compActive ? "<b>ON</b> (compensating)" : "<b>ON</b>");
    }

    private void updateTelemetry() {
        double speed = tracker.speed();
        String aimWord = aimLocked ? col("#40E040", "<b>LOCKED</b>")
                : targetFound ? col("#FFE040", launchBlockReason.toString())
                  : col("#FF8040", ll.valid ? "WRONG TARGET" : "NO TARGET");
        String mode = aimCmdActive ? "LIMELIGHT AIM" : navCmdValid ? "AUTO NAV" : "MANUAL";

        telemetry.addLine("<b>" + col(alliance == ALLIANCE_RED ? "#FF6060" : "#6090FF", allianceName()) + "</b>  " + mode
                + "  <small>" + fmt("%.0f Hz", 1.0 / dt) + "</small>");
        telemetry.addLine("<b>ODOM</b> " + odomBadge() + fmt("  x %.1f  y %.1f  h %.0f&deg;  %.0f in/s",
                tracker.x, tracker.y, Math.toDegrees(tracker.h), speed));
        telemetry.addLine("<b>ASSIST</b> " + assistBadge());
        telemetry.addLine("<b>NAV</b> " + (autoNavEnabled ? "" : col("#6090FF", "[P2 DISABLED] ")) + navStatus
                + "  <small>cell: " + (cellPref == 0 ? "AUTO(" + (farHalf ? "far" : "audience") + ")" : cellPref == 1 ? "SCORING" : "AUDIENCE") + "</small>");
        telemetry.addLine("<b>AIM</b> " + aimWord + (targetFound ? fmt("  %s  tx %.1f  rng %.1f in  ty %.1f", CLUSTERS[selectedCluster], aimYaw, aimAxial, llTy) : "")
                + "  <small>tilt " + tilt.mode + " " + fmt("%.2f", tilt.pos) + "</small>");
        telemetry.addLine("<b>LAUNCH</b> " + fmt("%.0f / %.0f", launcher.getVelocity(), vel) + (launcherReady ? col("#40E040", " READY") : " spinning")
                + "   <b>BALLS</b> " + ballCount + "/4   intake " + (intakeActive ? "ON" : "off"));
        telemetry.addLine("<small>yaw err " + fmt("%.1f/%.1f", yawError, YAW_ERROR_TOL) + "  dist err " + fmt("%.1f/%.1f", axialError, AXIAL_ERROR_TOL)
                + "  good " + goodReadings + "  I: intake " + fmt("%.0f", intake.getCurrent(CurrentUnit.MILLIAMPS))
                + " transfer " + fmt("%.0f", transfer.getCurrent(CurrentUnit.MILLIAMPS))
                + " flower " + fmt("%.0f", flower.getCurrent(CurrentUnit.MILLIAMPS)) + " mA</small>");
        telemetry.update();

        if (now - lastPacket < 0.05) return;
        lastPacket = now;
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("01 mode", mode);
        packet.put("02 odom", tracker.fault ? "FAULT " + tracker.faultText : tracker.referenced ? "OK" : "UNREFERENCED " + tracker.refText);
        packet.put("03 x", tracker.x);
        packet.put("04 y", tracker.y);
        packet.put("05 heading deg", Math.toDegrees(tracker.h));
        packet.put("06 speed in/s", speed);
        packet.put("07 fwd/left vel", fmt("%.1f / %.1f", tracker.fwdVel, tracker.leftVel));
        packet.put("08 assist", assist.fallback ? "FALLBACK" : assist.enabled ? "ON" : "OFF");
        packet.put("09 comp ax/lat/yaw", fmt("%.2f / %.2f / %.2f", assist.compAx, assist.compLat, assist.compYaw));
        packet.put("10 drift timer", assist.driftTimer);
        packet.put("11 nav", navState + " | " + navStatus);
        packet.put("12 target", targetFound ? CLUSTERS[selectedCluster] : "none");
        packet.put("13 tx / range / ty", fmt("%.1f / %.1f / %.1f", aimYaw, aimAxial, llTy));
        packet.put("14 tilt", tilt.mode + " " + fmt("%.3f", tilt.pos));
        packet.put("15 launcher vel", launcher.getVelocity());
        packet.put("16 balls", ballCount);
        packet.put("17 yaw err", yawError);
        packet.put("18 dist err", axialError);
        packet.put("19 launch status", launchBlockReason.toString());
        packet.put("20 transfer mA", filteredTransferCurrent);

        Canvas c = packet.fieldOverlay();
        OdomLib.Overlay.field(c);
        OdomLib.Overlay.targets(c);
        if (navState != NavState.IDLE) OdomLib.Overlay.path(c, tracker.pose(), follower.wps, follower.idx);
        OdomLib.Overlay.robot(c, tracker.pose(), tracker.ok() ? "#3F51B5" : "#F44336");
        dashboard.sendTelemetryPacket(packet);
    }
    private void handleEmergencyOdomReset() {
        boolean resetChord = gamepad2.back && gamepad2.start;

        if (!resetChord) {
            odomResetStartTime = -1;
            odomResetTriggered = false;
            return;
        }

        if (odomResetTriggered) {
            return;
        }

        if (odomResetStartTime < 0) {
            odomResetStartTime = getRuntime();
        }

        if (getRuntime() - odomResetStartTime >= ODOM_RESET_HOLD_SECONDS) {
            odomResetTriggered = true;

            // Reset the Pinpoint and its IMU.
            pinpoint.resetPosAndIMU();

            // Reconfigure the tracker.
            tracker.configure();

            // Restore the configured starting pose.
            if (alliance == ALLIANCE_RED) {
                tracker.setPose(
                        OdomConfig.RESET_RED_X_IN,
                        OdomConfig.RESET_RED_Y_IN,
                        OdomConfig.RESET_RED_HEADING_DEG
                );
            } else {
                tracker.setPose(
                        OdomConfig.RESET_BLUE_X_IN,
                        OdomConfig.RESET_BLUE_Y_IN,
                        OdomConfig.RESET_BLUE_HEADING_DEG
                );
            }
        }
    }
    private void checkBatteryVoltage() {

        double voltage = batterySensor.getVoltage();

        if (voltage < LOW_BATTERY_VOLTAGE
                && !lowBatteryAlertPlayed) {

            lowBatteryAlertPlayed = true;

            soundPool.play(
                    lowBatterySound,
                    1.0f,
                    1.0f,
                    1,
                    0,
                    1.0f
            );
        }

        telemetry.addData("BATTERY", "%.2f V", voltage);
    }

}