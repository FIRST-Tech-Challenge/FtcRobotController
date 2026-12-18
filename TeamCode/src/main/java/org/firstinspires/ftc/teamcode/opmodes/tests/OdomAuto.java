
package org.firstinspires.ftc.teamcode.opmodes.tests;

import static org.firstinspires.ftc.teamcode.opmodes.tests.FlightPathTesting.ALLIANCE_BLUE;
import static org.firstinspires.ftc.teamcode.opmodes.tests.FlightPathTesting.ALLIANCE_RED;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

@Autonomous(name = "Odom Auto - 2 Flowers", group = "Odom")
public class OdomAuto extends LinearOpMode {

    // ============================================================
    // 1. CONFIGURATION
    // ============================================================

    // ALLIANCE
    public static int DEFAULT_ALLIANCE = ALLIANCE_RED;

    // LAUNCHER
    public static PIDFCoefficients Pidf =
            new PIDFCoefficients(35, 1, 2.5, 13);

    public static double launcherVelocity = 1880;
    public static double launcherVelocityTolerance = 41;

    // INTAKE
    public static double intakePower = -0.8;
    public static double transferPower = 0.7;
    public static double flowerCollectPower = 0.3;
    public static boolean EmergencyStopEnabled = true;

    // FEEDER
    public static double FEEDER_OPEN = 0.04;
    public static double FEEDER_CLOSED = 0.3;

    // LIMELIGHT
    public static double pythonPipeline = 3;
    public static double maxLimelightStalenessMs = 150;

    // AIMING
    public static double axialTargetInches = 63.5;
    public static boolean tipDetectiondone = false;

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

    // SHOOTING
    public static double shootFeedTimeS = 2.5;
    public static double shootAimTimeoutS = 20.0;

    // FLOWERS
    public static int FLOWERS_TO_COLLECT = 2;

    public static double driveLegTimeoutS = 16.0;
    public static double dockTimeoutS = 4.0;

    // ============================================================
    // EMERGENCY PARKING
    // ============================================================

    // Automatically abandon the autonomous routine at 20 seconds.
    public static double PARK_START_TIME_S = 24.0;

    // Timeout for each parking movement.
    public static double PARK_TIMEOUT_S = 5.0;

    // PARK APPROACH POSITION
    public static double PARK_APPROACH_X = 58.6;
    public static double PARK_APPROACH_Y = 7;
    public static double PARK_APPROACH_HEADING = -90;

    // PARK PUSH POSITION
    public static double PARK_PUSH_X = 61;
    public static double PARK_PUSH_Y = -25;
    public static double PARK_PUSH_HEADING = -90;

    // ============================================================
    // 2. CONSTANTS / STATES
    // ============================================================

    private static final int RED = ALLIANCE_RED;
    private static final int BLUE = ALLIANCE_BLUE;
    private int FoundCluster;

    private enum State {

        PRELOAD_SHOOT,

        FLOWER_APPROACH,
        FLOWER_DOCK,
        FLOWER_COLLECT,
        FLOWER_RETRACT,
        TIP_CHECK,

        HIVE_TRAVEL,
        HIVE_SHOOT,

        PARK_APPROACH,
        PARK_PUSH,

        DONE,
        FAILED

    }

    // ============================================================
    // 3. HARDWARE
    // ============================================================

    private DcMotor FL, BL, FR, BR;

    private DcMotorEx launcher;
    private DcMotorEx intake;
    private DcMotorEx transfer;
    private DcMotorEx flower;

    private Servo feeder;
    private Servo limelightServo;

    private GoBildaPinpointDriver pinpoint;
    private Limelight3A limelight;

    private boolean started = false;

    // ============================================================
    // 4. ODOMETRY
    // ============================================================

    private OdomLib.Tracker tracker;

    private final OdomLib.Follower follower =
            new OdomLib.Follower();

    private OdomLib.LimelightTilt tilt;

    private final OdomLib.LLData ll =
            new OdomLib.LLData();

    // ============================================================
    // 5. TIMERS
    // ============================================================

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime runtime = new ElapsedTime();

    // ============================================================
    // 6. AUTONOMOUS VARIABLES
    // ============================================================

    private int alliance = DEFAULT_ALLIANCE;

    private int startHiveCluster;
    private int targetCluster;
    private int activeShootCluster;

    private int activeFlower = -1;
    private int flowersCollected = 0;

    private final boolean[] flowerVisited = new boolean[4];

    private State state = State.PRELOAD_SHOOT;

    private String status = "INITIALIZING";

    // ============================================================
    // 7. AIMING VARIABLES
    // ============================================================

    private double dt = 0.02;

    private double previousAxialError = 0;
    private double previousAxialTime = 0;
    private double axialIntegral = 0;

    private double shootFeedStart = -1;

    private double aimYaw;
    private double aimRange;
    private double aimTy;

    private double yawError;
    private double axialError;

    private double aimAxialCommand;
    private double aimYawCommand;

    private int goodReadings = 0;

    private boolean targetFound;
    private boolean aimLocked;
    private boolean autoLaunch;
    private boolean aimCommandActive;

    // ============================================================
    // 8. MAIN AUTONOMOUS
    // ============================================================

    @Override
    public void runOpMode() {

        initializeHardware();

        // INIT
        while (!isStarted() && !isStopRequested()) {

            if (gamepad1.b) alliance = RED;
            if (gamepad1.x) alliance = BLUE;

            tracker.update(0.02);

            telemetry.addLine("ODOM AUTO - 2 FLOWERS");

            telemetry.addData(
                    "Alliance",
                    alliance == RED ? "RED" : "BLUE"
            );

            telemetry.addData(
                    "Pose",
                    "X %.1f | Y %.1f | H %.1f",
                    tracker.x,
                    tracker.y,
                    Math.toDegrees(tracker.h)
            );

            telemetry.addData(
                    "Pinpoint",
                    "%s | Referenced=%s",
                    tracker.faultText,
                    tracker.referenced
            );

            telemetry.addLine("B = RED | X = BLUE");
            telemetry.addData("Emergency park", "%.1f seconds",
                    PARK_START_TIME_S);

            telemetry.update();

            sleep(20);
        }

        if (isStopRequested()) {
            safeStop();
            return;
        }

        // START POSE
        setConfiguredStartPose();

        runtime.reset();
        loopTimer.reset();
        stateTimer.reset();

        launcher.setVelocity(launcherVelocity);

        limelight.pipelineSwitch((int) pythonPipeline);
        limelight.start();

        feeder.setPosition(FEEDER_CLOSED);

        // Shoot preload directly from the starting position.
        enterState(
                State.PRELOAD_SHOOT,
                "SHOOTING PRELOAD FROM START"
        );

        // MAIN LOOP
        while (opModeIsActive()
                && state != State.DONE
                && state != State.FAILED) {

            dt = OdomLib.clamp(
                    loopTimer.seconds(),
                    0.001,
                    0.1
            );

            loopTimer.reset();

            tracker.update(dt);

            readLimelight();

            boolean shootingState =
                    state == State.PRELOAD_SHOOT
                            || state == State.HIVE_SHOOT;

            if (shootingState) {
                updateAim();
            } else {
                autoLaunch = false;
                aimLocked = false;
                aimCommandActive = false;
            }

            updateLimelightInputs();

            tilt.update(
                    targetFound,
                    aimTy,
                    shootingState,
                    runtime.seconds()
            );

            // ODOMETRY SAFETY
            if (!tracker.ok()) {

                fail("ODOMETRY LOST: " + tracker.faultText);

            }

            // EMERGENCY PARKING
            else if (
                    runtime.seconds() >= PARK_START_TIME_S
                            && state != State.PARK_APPROACH
                            && state != State.PARK_PUSH
                    && EmergencyStopEnabled
            ) {

                startPark();

            }

            // NORMAL STATE MACHINE
            else {

                updateStateMachine();
            }

            updateDrive();
            updateMechanisms();
            updateTelemetry();

            idle();
        }

        safeStop();

        limelight.stop();

        telemetry.addData(
                "AUTO RESULT",
                state == State.DONE ? "COMPLETE" : status
        );

        telemetry.update();
    }

    // ============================================================
    // 9. HARDWARE INITIALIZATION
    // ============================================================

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

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class,
                "pinpoint"
        );

        // LAUNCHER
        launcher.setDirection(DcMotor.Direction.REVERSE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launcher.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                Pidf
        );

        // INTAKE
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // DRIVE
        FL.setDirection(DcMotor.Direction.REVERSE);
        BL.setDirection(DcMotor.Direction.REVERSE);

        FR.setDirection(DcMotor.Direction.FORWARD);
        BR.setDirection(DcMotor.Direction.FORWARD);

        FL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flower.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        // ODOMETRY
        tracker = new OdomLib.Tracker(pinpoint);
        tracker.configure();

        // LIMELIGHT
        tilt = new OdomLib.LimelightTilt(limelightServo);

        limelightServo.setPosition(OdomConfig.LL_SERVO_HOME);

        feeder.setPosition(FEEDER_CLOSED);
    }

    // ============================================================
    // 10. STARTING POSE / ALLIANCE
    // ============================================================

    private void setConfiguredStartPose() {

        boolean red = alliance == RED;

        if (red) {

            startHiveCluster = 0;
            targetCluster = 1;

        } else {

            startHiveCluster = 2;
            targetCluster = 3;
        }

        activeShootCluster = startHiveCluster;

        double x = red
                ? OdomConfig.RESET_RED_X_IN
                : OdomConfig.RESET_BLUE_X_IN;

        double y = red
                ? -OdomConfig.RESET_RED_Y_IN
                : -OdomConfig.RESET_BLUE_Y_IN;

        double heading = red
                ? -OdomConfig.RESET_RED_HEADING_DEG
                : -OdomConfig.RESET_BLUE_HEADING_DEG;

        tracker.setPose(
                x,
                y,
                Math.toRadians(heading)
        );

        tracker.referenced = true;
        tracker.refText = "";
    }

    // ============================================================
    // 11. LIMELIGHT
    // ============================================================

    private void readLimelight() {
        FoundCluster = -1;
        targetFound = false;

        aimYaw = 0;
        aimRange = 0;
        aimTy = 0;

        OdomLib.readLL(
                limelight,
                ll,
                maxLimelightStalenessMs
        );

        if (!ll.valid) return;
        FoundCluster = ll.cluster;
        if (ll.cluster != activeShootCluster) return;

        targetFound = true;

        aimYaw = ll.tx;
        aimRange = ll.rangeIn;
        aimTy = ll.ty;
    }

    private void updateLimelightInputs() {

        int flags = 4;

        if (state == State.PRELOAD_SHOOT
                || state == State.HIVE_SHOOT) {
            flags |= 1;
        }

        if (aimLocked) {
            flags |= 2;
        }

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

    // ============================================================
    // 12. AIM CONTROLLER
    // ============================================================

    private void updateAim() {

        aimLocked = false;
        aimCommandActive = false;

        aimAxialCommand = 0;
        aimYawCommand = 0;

        autoLaunch = false;

        boolean launcherReady =
                Math.abs(
                        launcher.getVelocity() - launcherVelocity
                ) <= launcherVelocityTolerance;

        if (!targetFound) {

            goodReadings = 0;

            resetAimPid();

            return;
        }

        yawError = aimYaw;

        axialError = aimRange - axialTargetInches;

        // YAW
        double angularVelocity = tracker.w;

        double autoYaw =
                -yawError * yawGain
                        - angularVelocity * rotationVelocityGain;

        autoYaw = OdomLib.clamp(
                autoYaw,
                -maxAutoYaw,
                maxAutoYaw
        );

        // RANGE
        double now = runtime.seconds();

        double pdt = now - previousAxialTime;

        double autoAxial = axialError * axialP;

        if (previousAxialTime != 0 && pdt > 0 && pdt < 0.1) {

            axialIntegral += axialError * pdt;

            autoAxial += axialIntegral * axialI;

            autoAxial +=
                    ((axialError - previousAxialError) / pdt)
                            * axialD;
        }

        autoAxial += Math.signum(axialError) * axialF;

        autoAxial = OdomLib.clamp(
                autoAxial,
                -maxAutoAxial,
                maxAutoAxial
        );

        previousAxialError = axialError;
        previousAxialTime = now;

        aimAxialCommand = autoAxial;
        aimYawCommand = -autoYaw;

        aimCommandActive = true;

        // SHOOTING CONDITIONS
        boolean yawAligned =
                Math.abs(yawError) <= yawErrorTolerance;

        boolean rangeAligned =
                Math.abs(axialError) <= axialErrorTolerance;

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

    // ============================================================
    // 13. STATE MACHINE
    // ============================================================

    private void updateStateMachine() {

        switch (state) {

            // ----------------------------------------------------
            // PRELOAD
            // ----------------------------------------------------

            case PRELOAD_SHOOT:

                status = "AIMING / SHOOTING PRELOAD";

                if (!started) {
                    startHiveTravel(startHiveCluster, false);
                    started = true;
                }

                if (autoLaunch) {

                    if (shootFeedStart < 0) {
                        shootFeedStart = runtime.seconds();
                    }

                    if (runtime.seconds() - shootFeedStart
                            >= shootFeedTimeS) {

                        beginNextFlower();
                    }

                } else if (stateTimer.seconds() > shootAimTimeoutS) {

                    fail("PRELOAD AIM TIMEOUT");
                }

                break;

            // ----------------------------------------------------
            // FLOWER APPROACH
            // ----------------------------------------------------

            case FLOWER_APPROACH: {

                boolean done = follower.update(tracker);

                status = "DRIVING TO FLOWER " + activeFlower;

                if (done) {

                    OdomLib.Pose dock =
                            OdomLib.Targets.flower(
                                    activeFlower,
                                    OdomConfig.FLOWER_DOCK_DIST_IN
                            );

                    follower.start(
                            tracker.pose(),
                            dock.x,
                            dock.y,
                            dock.h,
                            false,
                            OdomConfig.DOCK_SPEED_INPS
                    );

                    flower.setPower(0.4);

                    enterState(
                            State.FLOWER_DOCK,
                            "DOCKING FLOWER"
                    );

                } else if (stateTimer.seconds() > driveLegTimeoutS) {

                    fail("FLOWER APPROACH TIMEOUT");
                }

                break;
            }

            // ----------------------------------------------------
            // FLOWER DOCK
            // ----------------------------------------------------

            case FLOWER_DOCK: {

                boolean done = follower.update(tracker);

                status = "DOCKING FLOWER " + activeFlower;

                flower.setPower(-0.25);

                if (done) {

                    enterState(
                            State.FLOWER_COLLECT,
                            "COLLECTING FLOWER"
                    );


                } else if (stateTimer.seconds() > dockTimeoutS) {

                    fail("FLOWER DOCK TIMEOUT");
                }

                break;
            }

            // ----------------------------------------------------
            // FLOWER COLLECTION
            // ----------------------------------------------------

            case FLOWER_COLLECT:

                follower.update(tracker);

                status = "COLLECTING FLOWER " + activeFlower;

                if (stateTimer.seconds() >= OdomConfig.FLOWER_COLLECT_S) {

                    flowerVisited[activeFlower] = true;

                    flowersCollected++;

                    OdomLib.Pose approach =
                            OdomLib.Targets.flower(
                                    activeFlower,
                                    OdomConfig.FLOWER_APPROACH_DIST_IN
                            );

                    follower.start(
                            tracker.pose(),
                            approach.x,
                            approach.y,
                            approach.h,
                            false,
                            OdomConfig.DOCK_SPEED_INPS
                    );

                    enterState(
                            State.FLOWER_RETRACT,
                            "RETRACTING FROM FLOWER"
                    );
                }

                break;

            // ----------------------------------------------------
            // FLOWER RETRACT
            // ----------------------------------------------------

            case FLOWER_RETRACT: {

                boolean done = follower.update(tracker);

                status = "RETRACTING FROM FLOWER " + activeFlower;

                flower.setPower(-0.5);

                if (done || stateTimer.seconds() > dockTimeoutS) {

                    if (!tipDetectiondone) {
                        tipDetectiondone = true;

                        // Physically travel to the starting hive first.
                        OdomLib.Pose shot =
                                OdomLib.Targets.shoot(startHiveCluster);

                        follower.start(
                                tracker.pose(),
                                shot.x,
                                shot.y,
                                shot.h,
                                true,
                                0
                        );

                        enterState(
                                State.TIP_CHECK,
                                "TRAVELING TO START HIVE FOR TIP CHECK"
                        );

                    } else {
                        startHiveTravel(targetCluster, false);
                    }
                }

                break;
            }

            case TIP_CHECK: {

                boolean done = follower.update(tracker);

                status = "TRAVELING TO START HIVE FOR TIP CHECK";

                if (done) {

                    // Read Limelight once the robot reaches the starting hive.
                    readLimelight();

                    if (ll.valid && FoundCluster == startHiveCluster) {

                        startHiveTravel(startHiveCluster, false);

                    } else {

                        startHiveTravel(targetCluster, false);
                    }
                }

                break;
            }

            // ----------------------------------------------------
            // HIVE TRAVEL
            // ----------------------------------------------------

            case HIVE_TRAVEL: {

                boolean done = follower.update(tracker);

                status = "TRAVELING TO HIVE "
                        + OdomLib.Field.CLUSTER_NAMES[targetCluster];

                if (done) {

                    enterState(
                            State.HIVE_SHOOT,
                            "AIMING AT HIVE"
                    );

                } else if (stateTimer.seconds() > driveLegTimeoutS) {

                    fail("HIVE TRAVEL TIMEOUT");
                }

                break;
            }

            // ----------------------------------------------------
            // HIVE SHOOT
            // ----------------------------------------------------

            case HIVE_SHOOT:

                status = "AIMING / SHOOTING AT HIVE";

                if (autoLaunch) {

                    if (shootFeedStart < 0) {
                        shootFeedStart = runtime.seconds();
                    }

                    if (runtime.seconds() - shootFeedStart
                            >= shootFeedTimeS) {

                        if (flowersCollected >= FLOWERS_TO_COLLECT) {

                            finishAuto();

                        } else {

                            beginNextFlower();
                        }
                    }

                } else if (stateTimer.seconds() > shootAimTimeoutS) {

                    fail("HIVE AIM TIMEOUT");
                }

                break;

            // ----------------------------------------------------
            // PARKING
            // ----------------------------------------------------

            case PARK_APPROACH:
            case PARK_PUSH:

                updatePark();

                break;

            case DONE:
            case FAILED:

                break;
        }
    }

    // ============================================================
    // 14. FLOWER MANAGER
    // ============================================================

    private void beginNextFlower() {

        if (flowersCollected >= FLOWERS_TO_COLLECT) {

            finishAuto();

            return;
        }

        activeFlower = chooseNearestUnvisitedFlower();

        if (activeFlower < 0) {

            fail("NOT ENOUGH ENABLED FLOWERS");

            return;
        }

        OdomLib.Pose approach =
                OdomLib.Targets.flower(
                        activeFlower,
                        OdomConfig.FLOWER_APPROACH_DIST_IN
                );

        follower.start(
                tracker.pose(),
                approach.x,
                approach.y,
                approach.h,
                true,
                0
        );

        flower.setPower(0);

        enterState(
                State.FLOWER_APPROACH,
                "APPROACHING FLOWER " + activeFlower
        );
    }

    private boolean isFlowerAllowed(int index) {

        if (alliance == RED) {

            return index == 0 || index == 2;
        }

        return index == 1 || index == 3;
    }

    private int chooseNearestUnvisitedFlower() {

        int best = -1;

        double bestDistance = Double.POSITIVE_INFINITY;

        for (int i = 0; i < 4; i++) {

            if (!isFlowerAllowed(i)) continue;

            if (flowerVisited[i]) continue;

            if (!OdomConfig.flowerEnabled(i)) continue;

            double[] position =
                    OdomLib.Field.flowerPos(
                            i,
                            OdomConfig.FLOWER_ALONG_IN
                    );

            double distance = Math.hypot(
                    position[0] - tracker.x,
                    position[1] - tracker.y
            );

            if (distance < bestDistance) {

                bestDistance = distance;

                best = i;
            }
        }

        return best;
    }

    // ============================================================
    // 15. HIVE MOVEMENT
    // ============================================================

    private void startHiveTravel(int cluster, boolean check_tip) {

        if (check_tip) {
            TipCheck();
            return;
        }

        activeShootCluster = cluster;

        OdomLib.Pose shot = OdomLib.Targets.shoot(cluster);

        follower.start(
                tracker.pose(),
                shot.x,
                shot.y,
                shot.h,
                true,
                0
        );

        enterState(
                State.HIVE_TRAVEL,
                "TRAVELING TO HIVE"
        );
    }

    private void TipCheck() {

        // Read the raw Limelight result, not targetFound.
        readLimelight();

        int detectedCluster = FoundCluster;

        telemetry.addData("TIP CHECK VALID", ll.valid);
        telemetry.addData("TIP CHECK CLUSTER", detectedCluster);

        // Expected launch-area cluster was detected.
        // Any other result means use the alternate hive.
        if (ll.valid && detectedCluster == startHiveCluster) {

            startHiveTravel(startHiveCluster, false);

        } else {

            startHiveTravel(targetCluster, false);
        }
    }

    // ============================================================
    // 16. EMERGENCY PARKING
    // ============================================================

    private void startPark() {

        status = "EMERGENCY PARKING";

        // Stop mechanisms immediately.
        intake.setPower(0);
        transfer.setPower(0);
        flower.setPower(0);
        launcher.setVelocity(0);

        feeder.setPosition(FEEDER_CLOSED);

        // Disable aiming and shooting.
        autoLaunch = false;
        aimLocked = false;
        aimCommandActive = false;

        goodReadings = 0;

        // Cancel current movement.
        follower.clear();

        // Move to parking approach position.
        follower.start(
                tracker.pose(),
                PARK_APPROACH_X,
                PARK_APPROACH_Y,
                Math.toRadians(PARK_APPROACH_HEADING),
                true,
                0
        );

        enterState(
                State.PARK_APPROACH,
                "EMERGENCY: APPROACHING PARK"
        );
    }

    private void updatePark() {

        switch (state) {

            case PARK_APPROACH: {

                status = "EMERGENCY PARK: APPROACH";

                if (follower.update(tracker)) {

                    // Begin the push movement.
                    follower.start(
                            tracker.pose(),
                            PARK_PUSH_X,
                            PARK_PUSH_Y,
                            Math.toRadians(PARK_PUSH_HEADING),
                            false,
                            0
                    );

                    enterState(
                            State.PARK_PUSH,
                            "EMERGENCY PARK: PUSHING"
                    );

                } else if (stateTimer.seconds() >= PARK_TIMEOUT_S) {

                    fail("PARK APPROACH TIMEOUT");
                }

                break;
            }

            case PARK_PUSH: {

                status = "EMERGENCY PARK: PUSHING";

                if (follower.update(tracker)) {

                    follower.clear();

                    finishAuto();

                } else if (stateTimer.seconds() >= PARK_TIMEOUT_S) {

                    fail("PARK PUSH TIMEOUT");
                }

                break;
            }

            default:
                break;
        }
    }

    // ============================================================
    // 17. DRIVE CONTROLLER
    // ============================================================

    private void updateDrive() {

        double ax = 0;
        double lat = 0;
        double yaw = 0;

        boolean shooting =
                state == State.PRELOAD_SHOOT
                        || state == State.HIVE_SHOOT;

        if (shooting) {

            // Only move using Limelight aiming commands.
            // No follower is allowed to run during preload aiming.
            if (aimCommandActive) {

                ax = aimAxialCommand;
                yaw = aimYawCommand;
            }

        } else if (
                state == State.FLOWER_APPROACH
                        || state == State.FLOWER_DOCK
                        || state == State.FLOWER_COLLECT
                        || state == State.FLOWER_RETRACT
                        || state == State.HIVE_TRAVEL
                        || state == State.PARK_APPROACH
                        || state == State.PARK_PUSH
                        || state == State.TIP_CHECK
        ) {

            ax = follower.cmdAx;
            lat = follower.cmdLat;
            yaw = follower.cmdYaw;
        }

        double[] powers = OdomLib.mix(
                ax,
                lat,
                yaw,
                OdomConfig.NORMALIZE_DRIVE_POWERS
        );

        FL.setPower(powers[0]);
        FR.setPower(powers[1]);

        BL.setPower(powers[2]);
        BR.setPower(powers[3]);
    }

    // ============================================================
    // 18. MECHANISM CONTROLLER
    // ============================================================

    private void updateMechanisms() {

        boolean stopped =
                state == State.DONE
                        || state == State.FAILED
                        || state == State.PARK_APPROACH
                        || state == State.PARK_PUSH;

        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                Pidf
        );

        launcher.setVelocity(
                stopped ? 0 : launcherVelocity
        );

        boolean collecting =
                state == State.FLOWER_COLLECT;

        flower.setPower(
                collecting ? flowerCollectPower : 0
        );

        boolean feeding =
                state == State.PRELOAD_SHOOT
                        || state == State.HIVE_SHOOT
                        || collecting;

        intake.setPower(
                feeding ? intakePower : 0
        );

        transfer.setPower(
                feeding ? transferPower : 0
        );

        feeder.setPosition(
                autoLaunch && !stopped
                        ? FEEDER_OPEN
                        : FEEDER_CLOSED
        );
    }

    // ============================================================
    // 19. STATE MANAGEMENT
    // ============================================================

    private void enterState(State next, String message) {

        state = next;

        status = message;

        stateTimer.reset();

        goodReadings = 0;

        shootFeedStart = -1;

        resetAimPid();

        autoLaunch = false;

        aimLocked = false;

        aimCommandActive = false;
    }

    // ============================================================
    // 20. FINISH / FAIL / SAFETY
    // ============================================================

    private void finishAuto() {

        follower.clear();

        enterState(
                State.DONE,
                "AUTONOMOUS COMPLETE"
        );

        safeStop();
    }

    private void fail(String reason) {

        enterState(
                State.PARK_APPROACH,reason
        );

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

        if (feeder != null) {
            feeder.setPosition(FEEDER_CLOSED);
        }
    }

    // ============================================================
    // 21. TELEMETRY
    // ============================================================

    private void updateTelemetry() {

        telemetry.addData("STATE", state);

        telemetry.addData("STATUS", status);

        telemetry.addData(
                "ALLIANCE",
                alliance == RED ? "RED" : "BLUE"
        );

        telemetry.addData(
                "START HIVE",
                startHiveCluster
        );

        telemetry.addData(
                "TARGET HIVE",
                targetCluster >= 0
                        ? OdomLib.Field.CLUSTER_NAMES[targetCluster]
                        : "NOT SELECTED"
        );

        telemetry.addData(
                "POSE",
                "X %.1f | Y %.1f | H %.1f",
                tracker.x,
                tracker.y,
                Math.toDegrees(tracker.h)
        );

        telemetry.addData(
                "ODOMETRY",
                "%s | Referenced=%s",
                tracker.faultText,
                tracker.referenced
        );

        telemetry.addData(
                "FLOWERS",
                "%d / %d",
                flowersCollected,
                FLOWERS_TO_COLLECT
        );

        telemetry.addData(
                "CURRENT FLOWER",
                activeFlower
        );

        telemetry.addData(
                "VISITED",
                visitedText()
        );

        telemetry.addData(
                "LIMELIGHT",
                targetFound
                        ? String.format(
                        Locale.US,
                        "Cluster %d | TX %.1f | Range %.1f",
                        ll.cluster,
                        aimYaw,
                        aimRange
                )
                        : "NO MATCHING TARGET"
        );

        telemetry.addData(
                "AIM",
                "Locked=%s | Launch=%s",
                aimLocked,
                autoLaunch
        );

        telemetry.addData(
                "AIM ERRORS",
                "Yaw %.1f | Range %.1f",
                yawError,
                axialError
        );

        telemetry.addData(
                "LAUNCHER",
                "%.0f / %.0f",
                launcher.getVelocity(),
                launcherVelocity
        );

        telemetry.addData(
                "PARK TIMER",
                "%.1f / %.1f seconds",
                runtime.seconds(),
                PARK_START_TIME_S
        );

        telemetry.addData(
                "ELAPSED",
                "%.1f seconds",
                runtime.seconds()
        );

        telemetry.update();
    }

    private String visitedText() {

        return String.format(
                Locale.US,
                "[%s,%s,%s,%s]",
                flowerVisited[0] ? "X" : " ",
                flowerVisited[1] ? "X" : " ",
                flowerVisited[2] ? "X" : " ",
                flowerVisited[3] ? "X" : " "
        );
    }
}
