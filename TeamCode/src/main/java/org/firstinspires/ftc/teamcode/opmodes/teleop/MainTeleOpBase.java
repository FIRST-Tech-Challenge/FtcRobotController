
package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;


/**
 * Shared TeleOp base class for Red and Blue alliances.
 *
 * Handles:
 * - Mecanum drive
 * - Limelight Python SnapScript targeting
 * - Automatic aiming and distance control
 * - Launcher, feeder, and intake
 * - Pinpoint odometry
 * - Limelight HUD communication
 *
 * Run MainTeleOpRed or MainTeleOpBlue.
 */
@Config
public abstract class MainTeleOpBase extends LinearOpMode {

    // =========================================================
    // ALLIANCE
    // =========================================================

    protected static final int ALLIANCE_RED = 1;
    protected static final int ALLIANCE_BLUE = 2;

    protected abstract int getAlliance();

    private static final String[] CLUSTERS = {
            "Red Scoring",
            "Red Audience",
            "Blue Scoring",
            "Blue Audience"
    };

    private boolean clusterAllowed(int cluster) {
        if (getAlliance() == ALLIANCE_RED) {
            return cluster == 0 || cluster == 1;
        }

        if (getAlliance() == ALLIANCE_BLUE) {
            return cluster == 2 || cluster == 3;
        }

        return true;
    }

    private String allianceName() {
        return getAlliance() == ALLIANCE_RED ? "RED" : "BLUE";
    }


    // =========================================================
    // DASHBOARD SETTINGS
    // =========================================================

    // Launcher
    public static PIDFCoefficients Pidf =
            new PIDFCoefficients(35, 1, 2.5, 13);

    private String order(int rank, String label) {
        StringBuilder prefix = new StringBuilder();
        for (int i = 0; i < rank; i++) {
            prefix.append('e'); // Zero-Width Space
        }
        return prefix.toString() + label;
    }
    //This function allows FTC Dashboard to order the telemetry correctly

    public static double vel = 1900;
    public static double LAUNCH_INTAKE_SPEED = 0.7;
    public static double LAUNCH_VELOCITY_TOLERANCE = 41;
    public static double intakePower = -0.8;
    public static double transferPower = 0.7;

    public static int CORRECT_READINGS_BEFORE_SHOOT = 10;

    // Feeder / Limelight servo
    public static double position = 0.15;

    // Automatic axial positioning
    public static double AXIAL_TARGET_INCHES = 63.5;

    public static double AXIAL_P = 0.06;
    public static double AXIAL_I = 0.0;
    public static double AXIAL_D = 0.0;
    public static double AXIAL_F = 0.0;

    public static double MAX_AUTO_AXIAL = 0.35;

    public static double AXIAL_ERROR_TOL = 1.5;
    public static double YAW_ERROR_TOL = 2;

    // Automatic yaw
    public static double yawGain = 0.05;
    public static double rotationVelocityGain = 0.12;
    public static double maxAutoYaw = 0.35;

    // Limelight
    public static final int pythonPipeline = 3;
    public static final double maxStalenessMs = 150;


    // =========================================================
    // HARDWARE
    // =========================================================

    private DcMotorEx launcher;
    private DcMotorEx intake;
    private DcMotorEx transfer;
    private DcMotorEx flower;

    private DcMotor FL;
    private DcMotor BL;
    private DcMotor FR;
    private DcMotor BR;

    private Servo feeder;
    private Servo limelightServo;
    private Servo lightRight;
    private Servo lightLeft;

    private Limelight3A limelight;
    private GoBildaPinpointDriver pinpoint;

    private FtcDashboard dashboard;


    // =========================================================
    // ROBOT STATE
    // =========================================================

    private boolean launcherActive = false;
    private boolean intakeActive = false;
    // Launch diagnostics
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

    // Launch diagnostics
    private LaunchBlockReason launchBlockReason = LaunchBlockReason.AUTO_AIM_OFF;

    private boolean launcherReady;
    private boolean axialAligned;
    private boolean yawAligned;
    private boolean AUTOLAUNCH = false;

    // Drive commands
    private double axial;
    private double lateral;
    private double yaw;

    // Drive motor powers
    private double frontLeftPower;
    private double frontRightPower;
    private double backLeftPower;
    private double backRightPower;

    // Pinpoint velocity
    private double forwardVelocity;
    private double sidewaysVelocity;
    private double angularVelocity;

    // Limelight targeting
    private double aimYaw;
    private double aimAxial;

    private double autoYaw;
    private double yawError;
    private double axialError;

    private boolean targetFound;
    private boolean aimLocked;

    private int selectedCluster = -1;

    // Axial PID state
    private double axialIntegral;
    private double previousAxialError;
    private long previousAxialTime;
    public double flowerToggle = 0.3;

    private int goodReadings = 0;

    private ElapsedTime blinkTimer = new ElapsedTime();


    // =========================================================
    // MAIN OP MODE
    // =========================================================

    @Override
    public void runOpMode() {

        dashboard = FtcDashboard.getInstance();

        telemetry = new MultipleTelemetry(
                telemetry,
                dashboard.getTelemetry()
        );

        initRobot();

        telemetry.addLine("Limelight Aim " + allianceName() + " Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // props to chad gpt for making this easier to understand :P


            // Update robot localization and velocity.
            updateOdometry();
            // Handle launcher, feeder, and intake.
            launcherAndIntake();
            // Calculate automatic and manual drive. (includes auto aiming)
            drive();
            //nball count
            updateBallCount();
            // Send robot information to the Limelight HUD.
            updateLimelightHUD();
            //update leds
            updateLEDS();
            // Display robot information.
            updateTelemetry();
        }

        limelight.stop();
        dashboard.stopCameraStream();
    }


    // =========================================================
    // INITIALIZATION
    // =========================================================

    private void initRobot() {

        // Hardware mapping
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

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class,
                "pinpoint"
        );


        // -------------------------
        // Launcher configuration
        // -------------------------

        launcher.setDirection(DcMotor.Direction.REVERSE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launcher.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                Pidf
        );


        // -------------------------
        // Intake configuration
        // -------------------------

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        // -------------------------
        // Drive configuration
        // -------------------------

        FL.setDirection(DcMotor.Direction.REVERSE);
        BL.setDirection(DcMotor.Direction.REVERSE);

        FR.setDirection(DcMotor.Direction.FORWARD);
        BR.setDirection(DcMotor.Direction.FORWARD);

        FL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        // -------------------------
        // Pinpoint configuration
        // -------------------------

        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );

        pinpoint.update();


        // -------------------------
        // Limelight configuration
        // -------------------------

        feeder.setPosition(0.04);

        limelight.pipelineSwitch(pythonPipeline);
        limelight.start();

        dashboard.startCameraStream(limelight, 10);
    }


    // =========================================================
    // LAUNCHER / MECHANISMS
    // =========================================================

    private void launcherAndIntake() {

        // Update PIDF continuously to allow Dashboard tuning.
        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                Pidf
        );


        // -------------------------
        // Launcher toggle
        // X = Toggle launcher
        // -------------------------

        if (gamepad1.xWasPressed()) {
            launcherActive = !launcherActive;
        }

        launcher.setVelocity(launcherActive ? vel : 0);


        // -------------------------
        // Feeder control
        // Left trigger = Retract feeder
        // Otherwise = Extend feeder
        // D-pad = Fine adjustment
        // -------------------------

        if ((gamepad1.left_trigger >= 0.3) || (AUTOLAUNCH)){
            feeder.setPosition(0.04);
        } else {
            feeder.setPosition(0.3);
        }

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


        // -------------------------
        // Intake toggle
        // Right bumper = Toggle intake
        // Triggers change intake speed
        // -------------------------

        if (gamepad1.rightBumperWasPressed()) {
            intakeActive = !intakeActive;
        }

        if (intakeActive) {
            intake.setPower(intakePower);
            transfer.setPower(transferPower);
        } else {
            intake.setPower(0);
            transfer.setPower(0);
        }

        if (gamepad1.left_bumper) {
            intake.setPower(-intakePower);
        }

        if (gamepad1.a) {
            flower.setPower(flowerToggle);
        } else if (gamepad1.b) {
             flower.setPower(-flowerToggle);
        } else {
            flower.setPower(0);
        }
    }


    // =========================================================
    // PINPOINT ODOMETRY
    // =========================================================

    private void updateOdometry() {

        pinpoint.update();

        forwardVelocity =
                pinpoint.getVelX(DistanceUnit.MM) / 1000.0;

        sidewaysVelocity =
                pinpoint.getVelY(DistanceUnit.MM) / 1000.0;

        angularVelocity =
                pinpoint.getHeadingVelocity(
                        UnnormalizedAngleUnit.RADIANS
                );
    }


    // =========================================================
    // AUTOMATIC AIM
    // =========================================================

    private void autoAim() {

        targetFound = false;
        aimLocked = false;
        selectedCluster = -1;

        autoYaw = 0;
        yawError = 0;
        axialError = 0;


        axialAligned = false;
        yawAligned = false;

        launcherReady =
                Math.abs(launcher.getVelocity() - vel)
                        <= LAUNCH_VELOCITY_TOLERANCE;

        // Read Limelight
        LLResult result = limelight.getLatestResult();

        if (result == null) {
            launchBlockReason = LaunchBlockReason.AUTO_AIM_OFF;
            aimYaw = 0;
            aimAxial = 0;
            return;
        }

        double[] py = result.getPythonOutput();

        boolean fresh =
                result.getStaleness() < maxStalenessMs;

        if (!fresh) {
            launchBlockReason = LaunchBlockReason.NO_TARGET_DETECTED;
            aimYaw = 0;
            aimAxial = 0;
            return;
        }

        if (py == null || py.length < 7) {
            launchBlockReason = LaunchBlockReason.NO_TARGET_DETECTED;
            aimYaw = 0;
            aimAxial = 0;
            return;
        }

        if (py[0] < 0.5) {
            launchBlockReason = LaunchBlockReason.NO_TARGET_DETECTED;
            aimYaw = 0;
            aimAxial = 0;
            return;
        }

        // Validate cluster
        int cluster = (int) Math.round(py[3]);

        if (cluster < 0 ||
                cluster >= CLUSTERS.length ||
                !clusterAllowed(cluster)) {

            launchBlockReason = LaunchBlockReason.INCORRECT_TARGET;
            aimYaw = 0;
            aimAxial = 0;
            return;
        }

        selectedCluster = cluster;
        targetFound = true;


        aimYaw = py[1];
        aimAxial = py[5] * 39.37;

        // Automatic yaw
        yawError = aimYaw;

        autoYaw =
                -yawError * yawGain
                        - angularVelocity * rotationVelocityGain;

        autoYaw = Math.max(
                -maxAutoYaw,
                Math.min(maxAutoYaw, autoYaw)
        );

        // Auto aim disabled: still report target information.
        if (gamepad1.right_trigger < 0.5) {
            launchBlockReason = LaunchBlockReason.AUTO_AIM_OFF;
            goodReadings = 0;
            AUTOLAUNCH = false;
            return;
        }

        // Axial PID
        axialError = -(AXIAL_TARGET_INCHES - aimAxial);

        long currentTime = System.nanoTime();

        double dt = previousAxialTime == 0
                ? 0
                : (currentTime - previousAxialTime) / 1e9;

        if (dt > 0 && dt < 0.1) {
            axialIntegral += axialError * dt;
        }

        double axialDerivative = dt > 0
                ? (axialError - previousAxialError) / dt
                : 0;

        axial =
                AXIAL_P * axialError
                        + AXIAL_I * axialIntegral
                        + AXIAL_D * axialDerivative
                        + AXIAL_F;

        axial = Math.max(
                -MAX_AUTO_AXIAL,
                Math.min(MAX_AUTO_AXIAL, axial)
        );

        previousAxialError = axialError;
        previousAxialTime = currentTime;

        // Override manual yaw
        yaw = -autoYaw;

        // Alignment checks
        axialAligned =
                Math.abs(axialError) <= AXIAL_ERROR_TOL;

        yawAligned =
                Math.abs(yawError) <= YAW_ERROR_TOL;

        // Determine why the robot cannot launch.
        if (!yawAligned) {
            launchBlockReason = LaunchBlockReason.YAW_NOT_ALIGNED;
            goodReadings = 0;

        } else if (!axialAligned) {
            launchBlockReason = LaunchBlockReason.AXIAL_NOT_ALIGNED;
            goodReadings = 0;

        } else if (!launcherReady) {
            launchBlockReason = LaunchBlockReason.LAUNCHER_SPINNING_UP;
            goodReadings -= 1;
        } else {
            launchBlockReason = LaunchBlockReason.READY;
            aimLocked = true;
            goodReadings += 1;
            if (goodReadings >= CORRECT_READINGS_BEFORE_SHOOT) {
                AUTOLAUNCH = true;
            }
        }
    }


    // =========================================================
    // DRIVE
    // =========================================================

    private void drive() {

        // -------------------------
        // Manual drive input
        // -------------------------

        axial = -gamepad1.left_stick_y;
        lateral = gamepad1.left_stick_x;
        yaw = gamepad1.right_stick_x;


        // -------------------------
        // Automatic aiming
        // Overrides manual axial/yaw
        // when right trigger is held.
        // -------------------------

        autoAim();


        // -------------------------
        // Mecanum calculations
        // -------------------------

        frontLeftPower = axial + lateral + yaw;
        frontRightPower = axial - lateral - yaw;

        backLeftPower = axial - lateral + yaw;
        backRightPower = axial + lateral - yaw;


        // -------------------------
        // Normalize motor powers
        // Prevent any motor from exceeding 1.0.
        // -------------------------

        double maxPower = Math.max(
                Math.max(
                        Math.abs(frontLeftPower),
                        Math.abs(frontRightPower)
                ),
                Math.max(
                        Math.abs(backLeftPower),
                        Math.abs(backRightPower)
                )
        );

        if (maxPower > 1.0) {
            frontLeftPower /= maxPower;
            frontRightPower /= maxPower;

            backLeftPower /= maxPower;
            backRightPower /= maxPower;
        }


        // -------------------------
        // Send motor powers
        // -------------------------

        FL.setPower(frontLeftPower);
        FR.setPower(frontRightPower);

        BL.setPower(backLeftPower);
        BR.setPower(backRightPower);


        // -------------------------
        // Limelight servo positioning
        // -------------------------

        limelightServo.setPosition(position);
    }

// =========================================================
// BALL COUNTING
// =========================================================

    public static double BALL_0_TO_1 = 450;
    public static double BALL_1_TO_2 = 1100;
    public static double BALL_2_TO_3 = 1750;
    public static double BALL_3_TO_4 = 2300;

    // Lower thresholds prevent count fluctuations
    public static double BALL_HYSTERESIS = 50;

    // Current smoothing
    public static double CURRENT_SMOOTHING = 0.3;

    private int ballCount = 0;

    private double transferCurrent = 0;
    private double filteredTransferCurrent = 0;

    private boolean currentInitialized = false;


    private void updateBallCount() {

        // Don't update the count when the transfer is stopped.
        if (transfer.getPower() <= 0.05) {
            return;
        }

        // Read transfer motor current in milliamps.
        transferCurrent = transfer.getCurrent(CurrentUnit.MILLIAMPS);

        // Smooth current readings.
        if (!currentInitialized) {
            filteredTransferCurrent = transferCurrent;
            currentInitialized = true;
        } else {
            filteredTransferCurrent =
                    CURRENT_SMOOTHING * transferCurrent
                            + (1 - CURRENT_SMOOTHING) * filteredTransferCurrent;
        }

        // Increasing ball count thresholds.
        double[] increaseThresholds = {
                BALL_0_TO_1,
                BALL_1_TO_2,
                BALL_2_TO_3,
                BALL_3_TO_4
        };

        // Allow multiple count changes if current jumps significantly.
        while (ballCount < 4 &&
                filteredTransferCurrent >= increaseThresholds[ballCount]) {

            ballCount++;
        }

        // Decreasing ball count thresholds.
        while (ballCount > 0 &&
                filteredTransferCurrent <
                        increaseThresholds[ballCount - 1] - BALL_HYSTERESIS) {

            ballCount--;
        }
    }



    // =========================================================
    // LIMELIGHT HUD COMMUNICATION
    // =========================================================

    private void updateLimelightHUD() {

        double headingDeg =
                pinpoint.getHeading(AngleUnit.DEGREES);

        // Bit flags:
        // 1 = Auto aim active
        // 2 = Target locked
        // 4 = Robot connected

        int flags = 4;

        if (gamepad1.right_trigger >= 0.5) {
            flags |= 1;
        }

        if (aimLocked) {
            flags |= 2;
        }

        limelight.updatePythonInputs(new double[]{

                headingDeg,                              // [0] Heading
                launcher.getVelocity(),                  // [1] Launcher velocity
                vel,                                     // [2] Launcher target
                Math.toDegrees(angularVelocity),         // [3] Yaw velocity
                flags,                                   // [4] Status flags
                forwardVelocity,                         // [5] Forward velocity
                sidewaysVelocity,                        // [6] Sideways velocity
                getAlliance(),                            // [7] Alliance
                Math.min(4, Math.max(0, ballCount))        // [8] Ball count
        });
    }


    // =========================================================
    // TELEMETRY
    // =========================================================


// =========================================================
// LED SYSTEM
// =========================================================

    // LED timing
    private ElapsedTime ledTimer = new ElapsedTime();

    // LED colors (goBILDA servo positions)
    private static final double LED_OFF = 0.000;
    private static final double LED_RED = 0.28;
    private static final double LED_ORANGE = 0.32;
    private static final double LED_YELLOW = 0.35;
    private static final double LED_GREEN = 0.500;
    private static final double LED_CYAN = 0.555;
    private static final double LED_BLUE = 0.611;
    private static final double LED_VIOLET = 0.722;
    private static final double LED_WHITE = 1.000;


    // Smoothly interpolate between two colors
    private double blendColor(double a, double b, double amount) {
        amount = Math.max(0, Math.min(1, amount));
        return a + (b - a) * amount;
    }


// =========================================================
// LED UPDATE
// =========================================================

    private void updateLEDS() {

        double time = ledTimer.seconds();

        // -----------------------------------------------------
        // LEFT LED: ROBOT STATUS
        // -----------------------------------------------------

        switch (launchBlockReason) {

            case AUTO_AIM_OFF:
                lightLeft.setPosition(
                        Math.sin(time * Math.PI) > 0
                                ? LED_RED : LED_OFF
                );
                break;

            case NO_TARGET_DETECTED:
                // Slow red pulse
                lightLeft.setPosition(
                        Math.sin(time * Math.PI * 2) > 0
                                ? LED_RED : LED_OFF
                );
                break;

            case INCORRECT_TARGET:
                // Fast orange blink
                lightLeft.setPosition(
                        ((int)(time * 4) % 2 == 0)
                                ? LED_ORANGE : LED_RED
                );
                break;

            case YAW_NOT_ALIGNED:
                // Blue indicates rotational alignment needed
                lightLeft.setPosition(LED_BLUE);
                break;

            case AXIAL_NOT_ALIGNED:
                // Cyan indicates distance alignment needed
                lightLeft.setPosition(LED_CYAN);
                break;

            case LAUNCHER_SPINNING_UP:
                if (AUTOLAUNCH) {
                    lightLeft.setPosition(
                            ((int)(time * 3) % 2 == 0)
                                    ? LED_GREEN : LED_WHITE
                    );
                    break;
                }
                // Pulsing yellow
                double pulse = (Math.sin(time * Math.PI) + 1) / 2;

                lightLeft.setPosition(
                        blendColor(LED_RED, LED_VIOLET, pulse)
                );
                break;

            case READY:
                if (AUTOLAUNCH) {
                    // Alternating green and white
                    lightLeft.setPosition(
                            ((int)(time * 3) % 2 == 0)
                                    ? LED_GREEN : LED_WHITE
                    );
                } else {
                    lightLeft.setPosition(LED_GREEN);
                }
                break;
        }
        if (ballCount == 0) {
            lightRight.setPosition(LED_OFF);
        } else if (ballCount == 1) {
            lightRight.setPosition(LED_RED);
        }  else if (ballCount == 2) {
            lightRight.setPosition(LED_ORANGE);
        }  else if (ballCount == 3) {
            lightRight.setPosition(LED_YELLOW);
        }  else if (ballCount == 4) {
            lightRight.setPosition(LED_GREEN);
            intake.setPower(-intakePower);
        }
    }

    private void updateTelemetry() {


        telemetry.addLine(order(0, "========== TARGETING =========="));

        telemetry.addData(
                order(1, "Target"),
                targetFound ? CLUSTERS[selectedCluster] : "NO TARGET"
        );

        telemetry.addData(
                order(2, "Launch Status"),
                launchBlockReason
        );

        telemetry.addData(
                order(3, "Aim Locked"),
                aimLocked ? "YES" : "NO"
        );

        telemetry.addData(
                order(4, "Yaw Error"),
                "%.2f / %.2f deg",
                yawError,
                YAW_ERROR_TOL
        );

        telemetry.addData(
                order(5, "Distance Error"),
                "%.2f / %.2f in",
                axialError,
                AXIAL_ERROR_TOL
        );

        telemetry.addData(
                order(6, "Measured Distance"),
                "%.2f / %.2f in",
                aimAxial,
                AXIAL_TARGET_INCHES
        );

        telemetry.addData(
                order(7, "Launcher Velocity"),
                "%.0f / %.0f RPM",
                launcher.getVelocity(),
                vel
        );

        telemetry.addData(
                order(8, "Velocity Error"),
                "%.0f RPM",
                Math.abs(launcher.getVelocity() - vel)
        );

        telemetry.addData(
                order(9, "Launcher Ready"),
                launcherReady ? "YES" : "NO"
        );

        telemetry.addData(
                order(10, "Yaw Aligned"),
                yawAligned ? "YES" : "NO"
        );

        telemetry.addData(
                order(11, "Distance Aligned"),
                axialAligned ? "YES" : "NO"
        );

        telemetry.addData(
                "Good readings",goodReadings
        );
        telemetry.addData("Intakecurrent", intake.getCurrent(CurrentUnit.MILLIAMPS));
        telemetry.addData("Transfer", transfer.getCurrent(CurrentUnit.MILLIAMPS));
        telemetry.addData("Ballcount", ballCount);
        telemetry.addData("Current flower", flower.getCurrent(CurrentUnit.MILLIAMPS));

        telemetry.update();
    }
}