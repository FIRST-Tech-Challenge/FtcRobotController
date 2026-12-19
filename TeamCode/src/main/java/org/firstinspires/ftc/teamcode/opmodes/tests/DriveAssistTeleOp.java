 package org.firstinspires.ftc.teamcode.opmodes.tests;

import android.media.AudioAttributes;
import android.media.SoundPool;

import com.acmerobotics.dashboard.FtcDashboard;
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
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.R;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

/**
 * Simplified Odom TeleOp.
 *
 * RETAINED:
 * - Mecanum driving
 * - Pinpoint odometry
 * - Drive assist
 * - Defense counter / drift compensation
 * - Limelight auto aim
 * - Launcher and feeder
 * - Intake and transfer
 * - Flower motor
 * - Ball counting
 * - Battery warning
 * - Dashboard telemetry
 *
 * REMOVED:
 * - Autonomous navigation
 * - Waypoint following
 * - Flower navigation
 * - Shoot navigation
 * - Automatic collection
 * - Corner reset controls
 * - Navigation state machine
 * - Path visualization
 *
 * CONTROLS:
 *
 * GAMEPAD 1:
 *   Sticks             Drive
 *   X                  Toggle launcher
 *   Right trigger      Limelight auto aim + launch
 *   Right bumper       Toggle intake
 *   Left bumper        Reverse intake
 *   Left trigger       Feeder retract
 *   D-pad up/down      Feeder adjustment
 *   D-pad left         Toggle drive assist / retry fallback
 *
 * GAMEPAD 2:
 *   A / B              Flower forward / reverse
 *   Right trigger      Reverse launcher
 *   Left bumper        Reverse intake
 *
 * ALLIANCE:
 *   B during INIT      RED
 *   X during INIT      BLUE
 *
 * RIGHT LED:
 *   GREEN              Drive assist healthy
 *   YELLOW             Defense counter compensating
 *   BLUE               Drive assist disabled
 *   RED blinking       Assist fallback
 *   RED solid          Pinpoint fault
 *
 * LEFT LED:
 *   Ball count
 */
@Config
@TeleOp(name = "DriveAssistTeleOp", group = "Odom")
public class DriveAssistTeleOp extends LinearOpMode {

    // =========================================
    // ================
    // CONFIGURATION
    // =========================================================

    public static final int ALLIANCE_RED = 1;
    public static final int ALLIANCE_BLUE = 2;

    public static int DEFAULT_ALLIANCE = ALLIANCE_RED;

    public static PIDFCoefficients Pidf =
            new PIDFCoefficients(35, 1, 2.5, 13);

    public static double vel = 1880;
    public static double LAUNCH_VELOCITY_TOLERANCE = 41;

    public static double intakePower = -0.8;
    public static double transferPower = 0.7;
    public static double turnspeed = 0.8;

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

    public static double LOW_BATTERY_VOLTAGE = 10.0;

    // =========================================================
    // LED COLORS
    // =========================================================

    private static final double LED_OFF = 0.000;
    private static final double LED_RED = 0.28;
    private static final double LED_ORANGE = 0.32;
    private static final double LED_YELLOW = 0.35;
    private static final double LED_GREEN = 0.500;
    private static final double LED_BLUE = 0.611;

    // Trapezoidal drive smoothing
    private double smoothAx = 0;
    private double smoothLat = 0;
    private double smoothYaw = 0;

    // Maximum input acceleration per second
    private static final double DRIVE_ACCEL = 2.5;
    private static final double DRIVE_DECEL = 3.5;

    // =========================================================
    // LAUNCH BLOCK REASONS
    // =========================================================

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

    // =========================================================
    // HARDWARE
    // =========================================================

    private DcMotor FL, BL, FR, BR;

    private DcMotorEx launcher;
    private DcMotorEx intake;
    private DcMotorEx transfer;
    private DcMotorEx flower;

    private Servo feeder;
    private Servo limelightServo;
    private Servo lightRight;
    private Servo lightLeft;

    private GoBildaPinpointDriver pinpoint;
    private Limelight3A limelight;

    private FtcDashboard dashboard;

    private VoltageSensor batterySensor;

    private SoundPool soundPool;
    private int lowBatterySound;

    // =========================================================
    // ODOMETRY / DRIVE ASSIST
    // =========================================================

    private OdomLib.Tracker tracker;

    private final OdomLib.Assist assist = new OdomLib.Assist();

    private OdomLib.LimelightTilt tilt;

    private final OdomLib.LLData ll = new OdomLib.LLData();

    // =========================================================
    // STATE
    // =========================================================

    private int alliance = ALLIANCE_RED;

    private final ElapsedTime runtime = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    private double dt = 0.02;
    private double now = 0;
    private double lastPacket = 0;

    private boolean launcherActive = true;
    private boolean intakeActive = false;

    private boolean AUTOLAUNCH = false;

    private boolean targetFound = false;
    private boolean axialAligned = false;
    private boolean yawAligned = false;
    private boolean launcherReady = false;
    private boolean aimLocked = false;

    private int selectedCluster = -1;
    private int goodReadings = 0;

    private double aimYaw = 0;
    private double aimAxial = 0;
    private double llTy = 0;

    private double yawError = 0;
    private double axialError = 0;

    private double aimAxialCmd = 0;
    private double aimYawCmd = 0;

    private boolean aimCmdActive = false;

    private double axialIntegral = 0;
    private double previousAxialError = 0;
    private double previousAxialTime = 0;

    private LaunchBlockReason launchBlockReason =
            LaunchBlockReason.AUTO_AIM_OFF;

    // =========================================================
    // BALL COUNT
    // =========================================================

    private int ballCount = 0;

    private double transferCurrent = 0;
    private double filteredTransferCurrent = 0;

    private boolean currentInitialized = false;

    // =========================================================
    // BATTERY
    // =========================================================

    private boolean lowBatteryAlertPlayed = false;

    // =========================================================
    // BUTTONS
    // =========================================================

    private final OdomLib.Btn bX1 = new OdomLib.Btn();
    private final OdomLib.Btn bRB1 = new OdomLib.Btn();
    private final OdomLib.Btn bDL1 = new OdomLib.Btn();

    // =========================================================
    // MAIN
    // =========================================================

    @Override
    public void runOpMode() {

        dashboard = FtcDashboard.getInstance();

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);

        initRobot();

        alliance = DEFAULT_ALLIANCE;

        // Alliance selection during INIT.
        while (!isStarted() && !isStopRequested()) {

            if (gamepad1.b) {
                alliance = ALLIANCE_RED;
            }

            if (gamepad1.x) {
                alliance = ALLIANCE_BLUE;
            }

            tracker.update(0.02);

            telemetry.addLine(
                    "<b>ALLIANCE: " + allianceName() + "</b>"
            );

            telemetry.addLine(
                    "B = RED | X = BLUE"
            );

            telemetry.addLine(
                    "ODOM: " + tracker.faultText
            );

            telemetry.addLine(
                    "POSE: " + fmt(
                            "X %.1f | Y %.1f | H %.1f",
                            tracker.x,
                            tracker.y,
                            Math.toDegrees(tracker.h)
                    )
            );

            telemetry.addLine(
                    "DRIVE ASSIST: " + (assist.enabled ? "ON" : "OFF")
            );

            telemetry.update();

            lightRight.setPosition(
                    alliance == ALLIANCE_RED ? LED_RED : LED_BLUE
            );

            sleep(20);
        }

        if (isStopRequested()) {
            shutdown();
            return;
        }

        runtime.reset();
        loopTimer.reset();

        // Prime buttons to prevent false button presses.
        bX1.prime(gamepad1.x);
        bRB1.prime(gamepad1.right_bumper);
        bDL1.prime(gamepad1.dpad_left);

        while (opModeIsActive()) {

            dt = OdomLib.clamp(
                    loopTimer.seconds(),
                    0.001,
                    0.1
            );

            loopTimer.reset();

            now = runtime.seconds();

            // Update Pinpoint measurements.
            tracker.update(dt);

            // Read Limelight.
            readLimelight();

            // Handle drive assist toggle.
            handleDriveAssistInput();

            // Run launcher and mechanisms.
            launcherAndIntake();

            // Run normal drive and defense counter.
            drive();

            // Maintain Limelight tilt tracking.
            tilt.update(
                    targetFound,
                    llTy,
                    false,
                    now
            );

            // Update ball counter.
            updateBallCount();

            // Update HUD and LEDs.
            updateLimelightHUD();
            updateLEDS();

            // Battery warning and telemetry.
            checkBatteryVoltage();
            updateTelemetry();
        }

        shutdown();
    }

    // =========================================================
    // INITIALIZATION
    // =========================================================

    private void initRobot() {

        launcher = hardwareMap.get(
                DcMotorEx.class, "launcher"
        );

        intake = hardwareMap.get(
                DcMotorEx.class, "intake"
        );

        transfer = hardwareMap.get(
                DcMotorEx.class, "transfer"
        );

        flower = hardwareMap.get(
                DcMotorEx.class, "flower"
        );

        FL = hardwareMap.get(DcMotor.class, "FL");
        BL = hardwareMap.get(DcMotor.class, "BL");
        FR = hardwareMap.get(DcMotor.class, "FR");
        BR = hardwareMap.get(DcMotor.class, "BR");

        feeder = hardwareMap.get(Servo.class, "feeder");

        limelightServo = hardwareMap.get(
                Servo.class, "limelightservo"
        );

        lightLeft = hardwareMap.get(
                Servo.class, "lightLeft"
        );

        lightRight = hardwareMap.get(
                Servo.class, "lightRight"
        );

        limelight = hardwareMap.get(
                Limelight3A.class, "limelight"
        );

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class, "pinpoint"
        );

        // Launcher.
        launcher.setDirection(DcMotor.Direction.REVERSE);

        launcher.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        launcher.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                Pidf
        );

        // Intake.
        intake.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        // Mecanum motors.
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

        // Initialize Pinpoint and drive assist.
        tracker = new OdomLib.Tracker(pinpoint);

        tracker.configure();

        /*
         * Establish a software starting reference at initialization.
         * The robot's starting position becomes (0, 0).
         *
         * This replaces the old corner-reset workflow.
         */
        tracker.setPose(0, 0, 0);

        tracker.referenced = true;
        tracker.refText = "";

        // Limelight tilt.
        tilt = new OdomLib.LimelightTilt(limelightServo);

        limelightServo.setPosition(0.15);

        // Feeder.
        feeder.setPosition(0.04);

        // Battery sensor.
        batterySensor = hardwareMap.voltageSensor.iterator().next();

        // Low battery sound.
        AudioAttributes audioAttributes =
                new AudioAttributes.Builder()
                        .setUsage(AudioAttributes.USAGE_GAME)
                        .setContentType(
                                AudioAttributes.CONTENT_TYPE_SONIFICATION
                        )
                        .build();

        soundPool = new SoundPool.Builder()
                .setMaxStreams(1)
                .setAudioAttributes(audioAttributes)
                .build();

        lowBatterySound = soundPool.load(
                hardwareMap.appContext,
                R.raw.low_battery,
                1
        );

        // Limelight.
        limelight.pipelineSwitch(pythonPipeline);
        limelight.start();

        dashboard.startCameraStream(limelight, 10);
    }

    // =========================================================
    // DRIVE ASSIST INPUT
    // =========================================================

    private void handleDriveAssistInput() {

        if (bDL1.hit(gamepad1.dpad_left)) {

            if (assist.fallback) {

                // Clear fallback and retry drive assist.
                assist.clearFallback();
                assist.enabled = true;

            } else {

                // Normal assist toggle.
                assist.enabled = !assist.enabled;
            }
        }
    }

    // =========================================================
    // LIMELIGHT
    // =========================================================

    private boolean clusterAllowed(int cluster) {

        if (alliance == ALLIANCE_RED) {
            return cluster == 0 || cluster == 1;
        }

        return cluster == 2 || cluster == 3;
    }

    private void readLimelight() {

        targetFound = false;
        selectedCluster = -1;

        aimYaw = 0;
        aimAxial = 0;
        llTy = 0;

        OdomLib.readLL(
                limelight,
                ll,
                maxStalenessMs
        );

        if (!ll.valid) {

            launchBlockReason =
                    LaunchBlockReason.NO_TARGET_DETECTED;

            return;
        }

        if (ll.cluster < 0 ||
                ll.cluster > 3 ||
                !clusterAllowed(ll.cluster)) {

            launchBlockReason =
                    LaunchBlockReason.INCORRECT_TARGET;

            return;
        }

        selectedCluster = ll.cluster;

        targetFound = true;

        aimYaw = ll.tx;
        aimAxial = ll.rangeIn;
        llTy = ll.ty;
    }

    // =========================================================
    // AUTO AIM PID
    // =========================================================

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

        launcherReady =
                Math.abs(launcher.getVelocity() - vel)
                        <= LAUNCH_VELOCITY_TOLERANCE;

        if (targetFound) {

            yawError = aimYaw;

            axialError =
                    aimAxial - AXIAL_TARGET_INCHES;

            yawAligned =
                    Math.abs(yawError) <= YAW_ERROR_TOL;

            axialAligned =
                    Math.abs(axialError) <= AXIAL_ERROR_TOL;
        }

        if (!requested) {

            goodReadings = 0;
            AUTOLAUNCH = false;

            resetAimPid();

            if (targetFound) {
                launchBlockReason =
                        LaunchBlockReason.AUTO_AIM_OFF;
            }

            return;
        }

        if (!targetFound) {

            goodReadings = 0;

            resetAimPid();

            AUTOLAUNCH = false;

            return;
        }

        // Yaw control.
        double angularVelocity = tracker.w;

        double autoYaw =
                -yawError * yawGain
                        - angularVelocity * rotationVelocityGain;

        autoYaw = OdomLib.clamp(
                autoYaw,
                -maxAutoYaw,
                maxAutoYaw
        );

        // Axial PID.
        double t = runtime.seconds();

        double pdt = t - previousAxialTime;

        double autoAxial = axialError * AXIAL_P;

        if (previousAxialTime != 0 &&
                pdt > 0 &&
                pdt < 0.1) {

            axialIntegral += axialError * pdt;

            autoAxial += axialIntegral * AXIAL_I;

            autoAxial +=
                    ((axialError - previousAxialError) / pdt)
                            * AXIAL_D;
        }

        autoAxial += Math.signum(axialError) * AXIAL_F;

        autoAxial = OdomLib.clamp(
                autoAxial,
                -MAX_AUTO_AXIAL,
                MAX_AUTO_AXIAL
        );

        previousAxialError = axialError;
        previousAxialTime = t;

        aimAxialCmd = autoAxial;
        aimYawCmd = -autoYaw;

        aimCmdActive = true;

        // Launch readiness.
        if (!yawAligned) {

            launchBlockReason =
                    LaunchBlockReason.YAW_NOT_ALIGNED;

            goodReadings = 0;

            AUTOLAUNCH = false;

        } else if (!axialAligned) {

            launchBlockReason =
                    LaunchBlockReason.AXIAL_NOT_ALIGNED;

            goodReadings = 0;

            AUTOLAUNCH = false;

        } else if (!launcherReady) {

            launchBlockReason =
                    LaunchBlockReason.LAUNCHER_SPINNING_UP;

            goodReadings = Math.max(
                    0,
                    goodReadings - 1
            );

            AUTOLAUNCH = false;

            aimAxialCmd = 0;
            aimYawCmd = 0;

        } else {

            launchBlockReason =
                    LaunchBlockReason.READY;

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
    // DRIVE
    // =========================================================

    private void drive() {

        double mAx = -gamepad1.left_stick_y;
        double mLat = gamepad1.left_stick_x;
        double mYaw = turnspeed * gamepad1.right_stick_x;

        // Auto aim takes priority when requested.
        autoAim(gamepad1.right_trigger >= 0.5);

        if (aimCmdActive || AUTOLAUNCH) {

            // Limelight aiming retains manual lateral movement.
            assist.passthrough(
                    aimAxialCmd,
                    mLat,
                    aimYawCmd,
                    dt
            );

        } else {

            /*
             * Normal driving.
             *
             * assist.apply() retains the existing drive assist,
             * drift detection, defense counter, and fallback.
             */
            assist.apply(
                    tracker,
                    mAx,
                    mLat,
                    mYaw,
                    true,
                    dt
            );
        }

        double[] p = OdomLib.mix(
                assist.out[0],
                assist.out[1],
                assist.out[2],
                OdomConfig.NORMALIZE_DRIVE_POWERS
        );

        // Optional drive smoothing.
        p[0] += FL.getPower() * DRIVESMOOTHFACTOR;
        p[1] += FR.getPower() * DRIVESMOOTHFACTOR;
        p[2] += BL.getPower() * DRIVESMOOTHFACTOR;
        p[3] += BR.getPower() * DRIVESMOOTHFACTOR;

        FL.setPower(p[0]);
        FR.setPower(p[1]);
        BL.setPower(p[2]);
        BR.setPower(p[3]);
    }

    // =========================================================
    // LAUNCHER / INTAKE / FLOWER
    // =========================================================

    private void launcherAndIntake() {

        // Dashboard PIDF tuning.
        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                Pidf
        );

        // Toggle launcher.
        if (bX1.hit(gamepad1.x)) {
            launcherActive = !launcherActive;
        }

        launcher.setVelocity(
                launcherActive ? vel : 0
        );

        // Reverse launcher.
        if (gamepad2.right_trigger >= 0.7) {
            launcher.setVelocity(-vel);
        }

        // Feeder.
        if (gamepad1.left_trigger >= 0.3 || AUTOLAUNCH) {
            feeder.setPosition(0.04);
            aimAxialCmd = 0;
            aimYawCmd = 0;
        } else {
            feeder.setPosition(0.3);
        }

        // Fine feeder adjustment.
        if (gamepad1.dpad_down) {
            feeder.setPosition(
                    Math.max(feeder.getPosition() - 0.01, 0)
            );
        }

        if (gamepad1.dpad_up) {
            feeder.setPosition(
                    Math.min(feeder.getPosition() + 0.01, 1)
            );
        }

        // Toggle intake.
        if (bRB1.hit(gamepad1.right_bumper)) {
            intakeActive = !intakeActive;
        }


        if (gamepad1.left_bumper || gamepad2.left_bumper) {
            intake.setPower(-intakePower);
            transfer.setPower(-transferPower);
        } else if (intakeActive) {
            intake.setPower(intakePower);
            transfer.setPower(transferPower);
        } else {
            intake.setPower(0);
            transfer.setPower(0);
        }

        // Reverse intake.


        // Manual flower motor.
        if (gamepad2.a) {

            flower.setPower(flowerToggle);

        } else if (gamepad2.b) {

            flower.setPower(-flowerToggle);

        } else {

            flower.setPower(0);
        }
    }

    // =========================================================
    // BALL COUNT
    // =========================================================

    private void updateBallCount() {

        if (transfer.getPower() <= 0.05) {
            return;
        }

        transferCurrent =
                transfer.getCurrent(CurrentUnit.MILLIAMPS);

        if (!currentInitialized) {

            filteredTransferCurrent = transferCurrent;
            currentInitialized = true;

        } else {

            filteredTransferCurrent =
                    CURRENT_SMOOTHING * transferCurrent
                            + (1 - CURRENT_SMOOTHING)
                            * filteredTransferCurrent;
        }

        double[] up = {
                BALL_0_TO_1,
                BALL_1_TO_2,
                BALL_2_TO_3,
                BALL_3_TO_4
        };

        while (ballCount < 4 &&
                filteredTransferCurrent >= up[ballCount]) {

            ballCount++;
        }

        while (ballCount > 0 &&
                filteredTransferCurrent <
                        up[ballCount - 1] - BALL_HYSTERESIS) {

            ballCount--;
        }
    }

    // =========================================================
    // LIMELIGHT HUD
    // =========================================================

    private void updateLimelightHUD() {

        // Bit flags:
        // 1 = auto aim active
        // 2 = target locked
        // 4 = robot connected

        int flags = 4;

        if (gamepad1.right_trigger >= 0.5) {
            flags |= 1;
        }

        if (aimLocked) {
            flags |= 2;
        }

        // Convert Pinpoint velocity to m/s.
        double forwardVelocity =
                tracker.fwdVel * 0.0254;

        double sidewaysVelocity =
                tracker.leftVel * 0.0254;

        limelight.updatePythonInputs(new double[]{

                Math.toDegrees(tracker.h),

                launcher.getVelocity(),

                vel,

                Math.toDegrees(tracker.omega),

                flags,

                forwardVelocity,

                sidewaysVelocity,

                alliance,

                Math.min(4, Math.max(0, ballCount))
        });
    }

    // =========================================================
    // BATTERY
    // =========================================================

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

        // Reset warning when battery is replaced or recharged.
        if (voltage >= LOW_BATTERY_VOLTAGE + 0.3) {
            lowBatteryAlertPlayed = false;
        }

        telemetry.addData(
                "BATTERY",
                "%.2f V",
                voltage
        );
    }

    // =========================================================
    // LEDS
    // =========================================================

    private double blink(double rate) {

        return (((int) (now * rate * 2)) % 2 == 0)
                ? 1
                : 0;
    }

    private double assistLed() {

        if (tracker.fault) {
            return LED_RED;
        }

        if (assist.fallback) {
            return blink(2) > 0 ? LED_RED : LED_OFF;
        }

        if (assist.driftConfirmed) {
            return LED_YELLOW;
        }

        if (!assist.enabled) {
            return LED_BLUE;
        }

        return LED_GREEN;
    }

    private void updateLEDS() {

        // Left LED = ball count.
        if (ballCount == 0) {

            lightLeft.setPosition(LED_OFF);

        } else if (ballCount == 1) {

            lightLeft.setPosition(LED_RED);

        } else if (ballCount == 2) {

            lightLeft.setPosition(LED_ORANGE);

        } else if (ballCount == 3) {

            lightLeft.setPosition(LED_YELLOW);

        } else {

            lightLeft.setPosition(LED_GREEN);

            intake.setPower(-intakePower);
        }

        // Right LED = drive assist / defense counter.
        lightRight.setPosition(assistLed());
    }

    // =========================================================
    // TELEMETRY
    // =========================================================

    private String allianceName() {

        return alliance == ALLIANCE_RED
                ? "RED"
                : "BLUE";
    }

    private static String fmt(String f, Object... a) {

        return String.format(Locale.US, f, a);
    }

    private static String col(String color, String text) {

        return "<font color='" + color + "'>" +
                text +
                "</font>";
    }

    private String odomBadge() {

        if (tracker.fault) {

            return col(
                    "#FF4040",
                    "<b>FAULT " + tracker.faultText + "</b>"
            );
        }

        if (!tracker.referenced) {

            return col(
                    "#FFA040",
                    "<b>UNREFERENCED</b>"
            );
        }

        return col("#40E040", "<b>OK</b>");
    }

    private String assistBadge() {

        if (assist.fallback) {

            return col(
                    "#FF4040",
                    "<b>FALLBACK: " +
                            assist.fallbackText +
                            "</b> (DPAD LEFT TO RETRY)"
            );
        }

        if (!assist.enabled) {

            return col(
                    "#6090FF",
                    "<b>OFF</b>"
            );
        }

        if (assist.driftConfirmed) {

            return col(
                    "#FFE040",
                    "<b>DEFENSE COUNTER ACTIVE: " +
                            assist.driftAxis +
                            "</b>"
            );
        }

        return col(
                "#40E040",
                "<b>ON</b>"
        );
    }

    private void updateTelemetry() {

        double speed = tracker.speed();

        String aimWord;

        if (aimLocked) {

            aimWord = col(
                    "#40E040",
                    "<b>LOCKED</b>"
            );

        } else if (targetFound) {

            aimWord = col(
                    "#FFE040",
                    launchBlockReason.toString()
            );

        } else {

            aimWord = col(
                    "#FF8040",
                    ll.valid ? "WRONG TARGET" : "NO TARGET"
            );
        }

        String mode =
                aimCmdActive ? "LIMELIGHT AIM" : "MANUAL";

        telemetry.addLine(
                "<b>" +
                        col(
                                alliance == ALLIANCE_RED
                                        ? "#FF6060"
                                        : "#6090FF",
                                allianceName()
                        ) +
                        "</b>  " +
                        mode +
                        "  <small>" +
                        fmt("%.0f Hz", 1.0 / dt) +
                        "</small>"
        );

        telemetry.addLine(
                "<b>ODOM</b> " +
                        odomBadge() +
                        fmt(
                                "  X %.1f  Y %.1f  H %.1f°  %.1f in/s",
                                tracker.x,
                                tracker.y,
                                Math.toDegrees(tracker.h),
                                speed
                        )
        );

        telemetry.addLine(
                "<b>DRIVE ASSIST</b> " +
                        assistBadge()
        );

        telemetry.addLine(
                "<b>AIM</b> " +
                        aimWord +
                        (
                                targetFound
                                        ? fmt(
                                        "  tx %.1f  rng %.1f in  ty %.1f",
                                        aimYaw,
                                        aimAxial,
                                        llTy
                                )
                                        : ""
                        ) +
                        "  <small>tilt " +
                        tilt.mode +
                        " " +
                        fmt("%.2f", tilt.pos) +
                        "</small>"
        );

        telemetry.addLine(
                "<b>LAUNCH</b> " +
                        fmt(
                                "%.0f / %.0f",
                                launcher.getVelocity(),
                                vel
                        ) +
                        (launcherReady
                                ? col("#40E040", " READY")
                                : " spinning") +
                        "   <b>BALLS</b> " +
                        ballCount +
                        "/4   intake " +
                        (intakeActive ? "ON" : "OFF")
        );

        telemetry.addLine(
                "<small>" +
                        fmt(
                                "Yaw err %.1f/%.1f  Dist err %.1f/%.1f  Good %d",
                                yawError,
                                YAW_ERROR_TOL,
                                axialError,
                                AXIAL_ERROR_TOL,
                                goodReadings
                        ) +
                        "</small>"
        );

        telemetry.addLine(
                "<small>" +
                        fmt(
                                "Intake %.0f mA | Transfer %.0f mA | Flower %.0f mA",
                                intake.getCurrent(CurrentUnit.MILLIAMPS),
                                transfer.getCurrent(CurrentUnit.MILLIAMPS),
                                flower.getCurrent(CurrentUnit.MILLIAMPS)
                        ) +
                        "</small>"
        );

        telemetry.update();

        // Dashboard packet.
        if (now - lastPacket < 0.05) {
            return;
        }

        lastPacket = now;

        TelemetryPacket packet = new TelemetryPacket();

        packet.put("01 mode", mode);

        packet.put(
                "02 odom",
                tracker.fault
                        ? "FAULT " + tracker.faultText
                        : tracker.referenced
                          ? "OK"
                          : "UNREFERENCED"
        );

        packet.put("03 x", tracker.x);
        packet.put("04 y", tracker.y);

        packet.put(
                "05 heading deg",
                Math.toDegrees(tracker.h)
        );

        packet.put("06 speed in/s", speed);

        packet.put(
                "07 fwd/left vel",
                fmt(
                        "%.1f / %.1f",
                        tracker.fwdVel,
                        tracker.leftVel
                )
        );

        packet.put(
                "08 assist",
                assist.fallback
                        ? "FALLBACK"
                        : assist.enabled
                          ? "ON"
                          : "OFF"
        );

        packet.put(
                "09 defense counter",
                assist.driftConfirmed
                        ? "ACTIVE: " + assist.driftAxis
                        : "INACTIVE"
        );

        packet.put(
                "10 comp ax/lat/yaw",
                fmt(
                        "%.2f / %.2f / %.2f",
                        assist.compAx,
                        assist.compLat,
                        assist.compYaw
                )
        );

        packet.put(
                "11 drift timer",
                assist.driftTimer
        );

        packet.put(
                "12 target",
                targetFound
                        ? String.valueOf(selectedCluster)
                        : "none"
        );

        packet.put(
                "13 tx / range / ty",
                fmt(
                        "%.1f / %.1f / %.1f",
                        aimYaw,
                        aimAxial,
                        llTy
                )
        );

        packet.put(
                "14 tilt",
                tilt.mode + " " + fmt("%.3f", tilt.pos)
        );

        packet.put(
                "15 launcher velocity",
                launcher.getVelocity()
        );

        packet.put("16 balls", ballCount);

        packet.put("17 yaw error", yawError);
        packet.put("18 axial error", axialError);

        packet.put(
                "19 launch status",
                launchBlockReason.toString()
        );

        packet.put(
                "20 transfer mA",
                filteredTransferCurrent
        );

        if (gamepad1.guide || gamepad2.guide) {
            telemetry.clearAll();
        }

        if (gamepad1.guide) {
            telemetry.addData("=== GAMEPAD 1 CONTROLS ===", "");
            telemetry.addData("Sticks", "Drive");
            telemetry.addData("X", "Toggle launcher");
            telemetry.addData("Right Trigger", "Limelight auto aim + launch");
            telemetry.addData("Right Bumper", "Toggle intake");
            telemetry.addData("Left Bumper", "Eject");
            telemetry.addData("Left Trigger", "Feeder retract");
            telemetry.addData("D-Pad Left", "Toggle drive assist / retry fallback");
        }

// Show Gamepad 2 controls when GUIDE is held.
        if (gamepad2.guide) {
            telemetry.addData("=== GAMEPAD 2 CONTROLS ===", "");
            telemetry.addData("A / B", "Flower forward / reverse");
            telemetry.addData("Right Trigger", "Reverse launcher");
            telemetry.addData("Left Bumper", "Eject");
        }

        dashboard.sendTelemetryPacket(packet);
    }

    // =========================================================
    // SHUTDOWN
    // =========================================================
    private void shutdown() {


        if (limelight != null) {
            limelight.stop();
        }

        if (dashboard != null) {
            dashboard.stopCameraStream();
        }

        if (soundPool != null) {
            soundPool.release();
        }
    }
}
