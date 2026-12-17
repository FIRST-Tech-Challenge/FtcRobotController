package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

/**
 * Autonomous sequence:
 * 1. Shoot the preload from the configured starting pose.
 * 2. Collect the nearest enabled flower.
 * 3. Drive to the opposite hive and shoot.
 * 4. Collect the nearest remaining enabled flower.
 * 5. Return to the same hive and shoot.
 *
 * The start pose is loaded from OdomConfig's alliance reset coordinates.
 * Verify those coordinates and the robot's physical placement before running.
 */
@Autonomous(name = "Odom Auto - 2 Flowers", group = "Odom")
public class OdomAuto extends LinearOpMode {

    // Keep these values consistent with OdomTeleOp.
    public static PIDFCoefficients Pidf = new PIDFCoefficients(35, 1, 2.5, 13);
    public static double launcherVelocity = 1880;
    public static double launcherVelocityTolerance = 41;
    public static double intakePower = -0.8;
    public static double transferPower = 0.7;
    public static double pythonPipeline = 3;
    public static double maxLimelightStalenessMs = 150;

    public static double axialTargetInches = 63.5;
    public static double axialP = 0.06;
    public static double axialI = 0.0;
    public static double axialD = 0.0;
    public static double axialF = 0.0;
    public static double maxAutoAxial = 0.30;
    public static double axialErrorTolerance = 2.0;
    public static double yawErrorTolerance = 2.0;
    public static double yawGain = 0.03;
    public static double rotationVelocityGain = 0.08;
    public static double maxAutoYaw = 0.30;

    public static int correctReadingsBeforeShoot = 1;
    public static double shootFeedTimeS = 2.5;
    public static double shootAimTimeoutS = 7.0;
    public static double driveLegTimeoutS = 16.0;
    public static double dockTimeoutS = 4.0;
    public static double flowerCollectPower = 0.3;

    // Alliance selection during INIT: B = red, X = blue.
    public static int DEFAULT_ALLIANCE = OdomTeleOp.ALLIANCE_RED;

    private static final int RED = OdomTeleOp.ALLIANCE_RED;
    private static final int BLUE = OdomTeleOp.ALLIANCE_BLUE;

    private enum State {
        PRELOAD_SHOOT,
        FLOWER_APPROACH,
        FLOWER_DOCK,
        FLOWER_COLLECT,
        FLOWER_RETRACT,
        HIVE_TRAVEL,
        HIVE_SHOOT,
        DONE,
        FAILED
    }

    private DcMotor FL, BL, FR, BR;
    private DcMotorEx launcher, intake, transfer, flower;
    private Servo feeder, limelightServo;
    private GoBildaPinpointDriver pinpoint;
    private Limelight3A limelight;

    private OdomLib.Tracker tracker;
    private final OdomLib.Follower follower = new OdomLib.Follower();
    private OdomLib.LimelightTilt tilt;
    private final OdomLib.LLData ll = new OdomLib.LLData();

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime runtime = new ElapsedTime();

    private final boolean[] flowerVisited = new boolean[4];

    private int alliance = DEFAULT_ALLIANCE;
    private int targetCluster = -1;
    private int activeFlower = -1;
    private int flowersCollected = 0;
    private int goodReadings = 0;

    private State state = State.PRELOAD_SHOOT;
    private String status = "INITIALIZING";

    private double dt = 0.02;
    private double previousAxialError = 0;
    private double previousAxialTime = 0;
    private double axialIntegral = 0;
    private double shootFeedStart = -1;

    private boolean targetFound;
    private boolean aimLocked;
    private boolean autoLaunch;
    private boolean aimCommandActive;
    private double aimYaw;
    private double aimRange;
    private double aimTy;
    private double aimAxialCommand;
    private double aimYawCommand;
    private double yawError;
    private double axialError;

    @Override
    public void runOpMode() {
        initializeHardware();

        alliance = DEFAULT_ALLIANCE;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.b) alliance = RED;
            if (gamepad1.x) alliance = BLUE;

            tracker.update(0.02);
            telemetry.addLine("ODOM AUTO - 2 FLOWERS");
            telemetry.addData("Alliance", alliance == RED ? "RED" : "BLUE");
            telemetry.addData("Current Pinpoint pose",
                    "x %.1f, y %.1f, heading %.1f deg",
                    tracker.x, tracker.y, Math.toDegrees(tracker.h));
            telemetry.addData("Pinpoint", "%s | referenced=%s",
                    tracker.faultText, tracker.referenced);
            telemetry.addLine("INIT: B = RED, X = BLUE");
            telemetry.addLine("At START, pose is set from OdomConfig RESET coordinates.");
            telemetry.addLine("Target hive is the opposite X-side hive, on the same Y half as start.");
            telemetry.update();
            sleep(20);
        }

        if (isStopRequested()) {
            safeStop();
            return;
        }

        // Establish the configured start pose in the same coordinate frame as OdomLib.
        setConfiguredStartPose();

        // Red starts at y < 0, so target the opposite-side blue audience cell (cluster 3).
        // Blue starts at y > 0, so target the opposite-side red scoring cell (cluster 0).
        targetCluster = alliance == RED ? 3 : 0;

        runtime.reset();
        loopTimer.reset();
        stateTimer.reset();

        launcher.setVelocity(launcherVelocity);
        intake.setPower(intakePower);
        transfer.setPower(transferPower);
        feeder.setPosition(0.3);

        limelight.pipelineSwitch((int) pythonPipeline);
        limelight.start();

        // First shot is from the start position; do not navigate to a different shot pose.
        enterState(State.PRELOAD_SHOOT, "SHOOT PRELOAD FROM START");

        while (opModeIsActive() && state != State.DONE && state != State.FAILED) {
            dt = OdomLib.clamp(loopTimer.seconds(), 0.001, 0.1);
            loopTimer.reset();

            tracker.update(dt);
            readLimelight();
            boolean shootingState = state == State.PRELOAD_SHOOT || state == State.HIVE_SHOOT;
            if (shootingState) updateAim();
            else {
                autoLaunch = false;
                aimLocked = false;
                aimCommandActive = false;
            }
            updateLimelightInputs();
            tilt.update(targetFound, aimTy, shootingState, runtime.seconds());

            if (!tracker.ok()) {
                fail("ODOMETRY LOST: " + tracker.faultText);
            } else {
                updateStateMachine();
            }

            updateDrive();
            updateMechanisms();
            updateTelemetry();
            idle();
        }

        safeStop();
        limelight.stop();

        telemetry.addData("AUTO RESULT", state == State.DONE ? "COMPLETE" : status);
        telemetry.update();
    }

    private void initializeHardware() {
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
        tracker.configure();

        tilt = new OdomLib.LimelightTilt(limelightServo);
        limelightServo.setPosition(OdomConfig.LL_SERVO_HOME);
        feeder.setPosition(0.3);
    }

    private void setConfiguredStartPose() {
        boolean red = alliance == RED;

        double x = red ? OdomConfig.RESET_RED_X_IN : OdomConfig.RESET_BLUE_X_IN;
        double y = red ? OdomConfig.RESET_RED_Y_IN : OdomConfig.RESET_BLUE_Y_IN;
        double headingDeg = red
                ? OdomConfig.RESET_RED_HEADING_DEG
                : OdomConfig.RESET_BLUE_HEADING_DEG;

        tracker.setPose(x, y, Math.toRadians(headingDeg));
        tracker.referenced = true;
        tracker.refText = "";
    }

    private void readLimelight() {
        targetFound = false;
        aimYaw = 0;
        aimRange = 0;
        aimTy = 0;

        OdomLib.readLL(limelight, ll, maxLimelightStalenessMs);
        if (!ll.valid || ll.cluster != targetCluster) {
            return;
        }

        targetFound = true;
        aimYaw = ll.tx;
        aimRange = ll.rangeIn;
        aimTy = ll.ty;
    }

    private void updateLimelightInputs() {
        int flags = 4;
        if (state == State.PRELOAD_SHOOT || state == State.HIVE_SHOOT) flags |= 1;
        if (aimLocked) flags |= 2;

        limelight.updatePythonInputs(new double[]{
                Math.toDegrees(tracker.h),
                launcher.getVelocity(),
                launcherVelocity,
                Math.toDegrees(tracker.omega),
                flags,
                tracker.fwdVel * 0.0254,
                tracker.leftVel * 0.0254,
                alliance == RED ? BLUE : RED,
                4
        });
    }

    private void updateAim() {
        aimLocked = false;
        aimCommandActive = false;
        aimAxialCommand = 0;
        aimYawCommand = 0;
        autoLaunch = false;

        boolean launcherReady =
                Math.abs(launcher.getVelocity() - launcherVelocity) <= launcherVelocityTolerance;

        if (!targetFound) {
            goodReadings = 0;
            resetAimPid();
            return;
        }

        yawError = aimYaw;
        axialError = aimRange - axialTargetInches;

        double angularVelocity = tracker.w;
        double autoYaw = -yawError * yawGain
                - angularVelocity * rotationVelocityGain;
        autoYaw = OdomLib.clamp(autoYaw, -maxAutoYaw, maxAutoYaw);

        double now = runtime.seconds();
        double pdt = now - previousAxialTime;
        double autoAxial = axialError * axialP;

        if (previousAxialTime != 0 && pdt > 0 && pdt < 0.1) {
            axialIntegral += axialError * pdt;
            autoAxial += axialIntegral * axialI;
            autoAxial += ((axialError - previousAxialError) / pdt) * axialD;
        }

        autoAxial += Math.signum(axialError) * axialF;
        autoAxial = OdomLib.clamp(autoAxial, -maxAutoAxial, maxAutoAxial);

        previousAxialError = axialError;
        previousAxialTime = now;

        aimAxialCommand = autoAxial;
        aimYawCommand = -autoYaw;
        aimCommandActive = true;

        boolean yawAligned = Math.abs(yawError) <= yawErrorTolerance;
        boolean rangeAligned = Math.abs(axialError) <= axialErrorTolerance;

        if (yawAligned && rangeAligned && launcherReady) {
            goodReadings++;
            if (goodReadings >= correctReadingsBeforeShoot) {
                aimLocked = true;
                autoLaunch = true;
                aimAxialCommand = 0;
                aimYawCommand = 0;
            }
        } else {
            goodReadings = 0;
        }
    }

    private void resetAimPid() {
        axialIntegral = 0;
        previousAxialError = 0;
        previousAxialTime = 0;
    }

    private void updateStateMachine() {
        switch (state) {
            case PRELOAD_SHOOT:
                status = "AIMING / SHOOTING PRELOAD";
                if (autoLaunch) {
                    if (shootFeedStart < 0) shootFeedStart = runtime.seconds();
                    if (runtime.seconds() - shootFeedStart >= shootFeedTimeS) {
                        intake.setPower(0);
                        transfer.setPower(0);
                        beginNextFlower();
                    }
                } else if (stateTimer.seconds() > shootAimTimeoutS) {
                    fail("PRELOAD AIM TIMEOUT - CHECK LIMELIGHT TARGET / START POSITION");
                }
                break;

            case FLOWER_APPROACH: {
                boolean done = follower.update(tracker);
                status = "DRIVING TO FLOWER " + activeFlower;
                if (done) {
                    OdomLib.Pose dock = OdomLib.Targets.flower(
                            activeFlower, OdomConfig.FLOWER_DOCK_DIST_IN);
                    follower.start(tracker.pose(), dock.x, dock.y, dock.h,
                            false, OdomConfig.DOCK_SPEED_INPS);
                    enterState(State.FLOWER_DOCK, "DOCKING FLOWER " + activeFlower);
                } else if (stateTimer.seconds() > driveLegTimeoutS) {
                    fail("FLOWER APPROACH TIMEOUT");
                }
                break;
            }

            case FLOWER_DOCK: {
                boolean done = follower.update(tracker);
                status = "DOCKING FLOWER " + activeFlower;
                if (done) {
                    enterState(State.FLOWER_COLLECT, "COLLECTING FLOWER " + activeFlower);
                } else if (stateTimer.seconds() > dockTimeoutS) {
                    fail("FLOWER DOCK TIMEOUT");
                }
                break;
            }

            case FLOWER_COLLECT:
                follower.update(tracker); // hold the dock pose while the mechanism collects
                status = "COLLECTING FLOWER " + activeFlower;
                if (stateTimer.seconds() >= OdomConfig.FLOWER_COLLECT_S) {
                    flowerVisited[activeFlower] = true;
                    flowersCollected++;

                    OdomLib.Pose approach = OdomLib.Targets.flower(
                            activeFlower, OdomConfig.FLOWER_APPROACH_DIST_IN);
                    follower.start(tracker.pose(), approach.x, approach.y, approach.h,
                            false, OdomConfig.DOCK_SPEED_INPS);
                    enterState(State.FLOWER_RETRACT, "RETRACTING FROM FLOWER " + activeFlower);
                }
                break;

            case FLOWER_RETRACT: {
                boolean done = follower.update(tracker);
                status = "RETRACTING FROM FLOWER " + activeFlower;
                if (done || stateTimer.seconds() > dockTimeoutS) {
                    startHiveTravel();
                }
                break;
            }

            case HIVE_TRAVEL: {
                boolean done = follower.update(tracker);
                status = "TRAVEL TO OPPOSITE HIVE " + OdomLib.Field.CLUSTER_NAMES[targetCluster];
                if (done) {
                    enterState(State.HIVE_SHOOT, "AIMING AT OPPOSITE HIVE");
                } else if (stateTimer.seconds() > driveLegTimeoutS) {
                    fail("HIVE TRAVEL TIMEOUT");
                }
                break;
            }

            case HIVE_SHOOT:
                status = "AIMING / SHOOTING OPPOSITE HIVE";
                if (autoLaunch) {
                    if (shootFeedStart < 0) shootFeedStart = runtime.seconds();
                    if (runtime.seconds() - shootFeedStart >= shootFeedTimeS) {
                        intake.setPower(0);
                        transfer.setPower(0);

                        if (flowersCollected < 2) {
                            beginNextFlower();
                        } else {
                            enterState(State.DONE, "AUTONOMOUS COMPLETE");
                        }
                    }
                } else if (stateTimer.seconds() > shootAimTimeoutS) {
                    fail("HIVE AIM TIMEOUT - CHECK LIMELIGHT TARGET");
                }
                break;

            default:
                break;
        }
    }

    private void beginNextFlower() {
        activeFlower = chooseNearestUnvisitedFlower();
        if (activeFlower < 0) {
            fail("FEWER THAN TWO ENABLED FLOWERS AVAILABLE");
            return;
        }

        OdomLib.Pose approach = OdomLib.Targets.flower(
                activeFlower, OdomConfig.FLOWER_APPROACH_DIST_IN);

        follower.start(tracker.pose(), approach.x, approach.y, approach.h,
                true, 0);

        flower.setPower(0);
        enterState(State.FLOWER_APPROACH, "APPROACHING FLOWER " + activeFlower);
    }

    private int chooseNearestUnvisitedFlower() {
        int best = -1;
        double bestDistance = Double.POSITIVE_INFINITY;

        for (int i = 0; i < 4; i++) {
            if (flowerVisited[i] || !OdomConfig.flowerEnabled(i)) continue;

            double[] position = OdomLib.Field.flowerPos(
                    i, OdomConfig.FLOWER_ALONG_IN);
            double distance = Math.hypot(position[0] - tracker.x,
                    position[1] - tracker.y);

            if (distance < bestDistance) {
                bestDistance = distance;
                best = i;
            }
        }
        return best;
    }

    private void startHiveTravel() {
        OdomLib.Pose shot = OdomLib.Targets.shoot(targetCluster);
        follower.start(tracker.pose(), shot.x, shot.y, shot.h, true, 0);
        enterState(State.HIVE_TRAVEL, "TRAVELING TO OPPOSITE HIVE");
    }

    private void enterState(State next, String message) {
        state = next;
        status = message;
        stateTimer.reset();
        goodReadings = 0;
        shootFeedStart = -1;
        resetAimPid();
        autoLaunch = false;
        aimLocked = false;
    }

    private void updateDrive() {
        double ax = 0;
        double lat = 0;
        double yaw = 0;

        boolean shooting = state == State.PRELOAD_SHOOT || state == State.HIVE_SHOOT;
        if (shooting) {
            if (aimCommandActive) {
                ax = aimAxialCommand;
                yaw = aimYawCommand;
            } else {
                follower.update(tracker);
                ax = follower.cmdAx;
                lat = follower.cmdLat;
                yaw = follower.cmdYaw;
            }
        } else if (state == State.FLOWER_APPROACH
                || state == State.FLOWER_DOCK
                || state == State.FLOWER_COLLECT
                || state == State.FLOWER_RETRACT
                || state == State.HIVE_TRAVEL) {
            ax = follower.cmdAx;
            lat = follower.cmdLat;
            yaw = follower.cmdYaw;
        }

        double[] powers = OdomLib.mix(ax, lat, yaw,
                OdomConfig.NORMALIZE_DRIVE_POWERS);

        FL.setPower(powers[0]);
        FR.setPower(powers[1]);
        BL.setPower(powers[2]);
        BR.setPower(powers[3]);
    }

    private void updateMechanisms() {
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, Pidf);
        launcher.setVelocity(state == State.DONE || state == State.FAILED ? 0 : launcherVelocity);

        boolean collecting = state == State.FLOWER_COLLECT;
        flower.setPower(collecting ? flowerCollectPower : 0);

        boolean feeding = state == State.PRELOAD_SHOOT || state == State.HIVE_SHOOT;
        if (feeding) {
            intake.setPower(intakePower);
            transfer.setPower(transferPower);
        } else if (collecting) {
            intake.setPower(intakePower);
            transfer.setPower(transferPower);
        } else {
            intake.setPower(0);
            transfer.setPower(0);
        }

        feeder.setPosition(autoLaunch ? 0.04 : 0.3);
    }

    private void fail(String reason) {
        status = reason;
        enterState(State.FAILED, reason);
        follower.clear();
        safeStop();
    }

    private void safeStop() {
        if (FL != null) FL.setPower(0);
        if (FR != null) FR.setPower(0);
        if (BL != null) BL.setPower(0);
        if (BR != null) BR.setPower(0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
        if (flower != null) flower.setPower(0);
        if (launcher != null) launcher.setVelocity(0);
        if (feeder != null) feeder.setPosition(0.3);
    }

    private void updateTelemetry() {
        telemetry.addData("State", state);
        telemetry.addData("Status", status);
        telemetry.addData("Alliance", alliance == RED ? "RED" : "BLUE");
        telemetry.addData("Target hive", targetCluster >= 0
                ? OdomLib.Field.CLUSTER_NAMES[targetCluster] : "not selected");
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f deg",
                tracker.x, tracker.y, Math.toDegrees(tracker.h));
        telemetry.addData("Odom", "%s / referenced=%s",
                tracker.faultText, tracker.referenced);
        telemetry.addData("Flower", "%d / 2  current=%d  visited=%s",
                flowersCollected, activeFlower, visitedText());
        if (targetFound) {
            telemetry.addData("Limelight", "cluster=%d tx=%.1f range=%.1f ty=%.1f",
                    ll.cluster, aimYaw, aimRange, aimTy);
        } else {
            telemetry.addData("Limelight", "no matching target");
        }
        telemetry.addData("Aim", "locked=%s autoLaunch=%s yawErr=%.1f rangeErr=%.1f",
                aimLocked, autoLaunch, yawError, axialError);
        telemetry.addData("Launcher", "%.0f / %.0f",
                launcher.getVelocity(), launcherVelocity);
        telemetry.addData("Elapsed", "%.1f s", runtime.seconds());
        telemetry.update();
    }

    private String visitedText() {
        return String.format(Locale.US, "[%s,%s,%s,%s]",
                flowerVisited[0] ? "X" : " ",
                flowerVisited[1] ? "X" : " ",
                flowerVisited[2] ? "X" : " ",
                flowerVisited[3] ? "X" : " ");
    }
}
