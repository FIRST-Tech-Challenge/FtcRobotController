package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.Line;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.TwoWheelConfig;
import com.pedropathing.revhub.localizers.TwoWheelLocalizer;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "Custom Pedro Pathing Auto", group = "Autonomous")
public class pedroPathing extends LinearOpMode {

    private Follower follower;
    private Path drivePath;

    // Target position: 24 inches forward from start
    private final Pose startPose  = PedroConstants.START_POSE;
    private final Pose targetPose = new Pose(24, 0, Math.toRadians(0));

    @Override
    public void runOpMode() {
        // --- 1. DRIVETRAIN INITIALIZATION ---
        MecanumConfig mecanumConfig = new MecanumConfig(config -> {
            config.frontLeftName.set(PedroConstants.LEFT_FRONT);
            config.backLeftName.set(PedroConstants.LEFT_REAR);
            config.frontRightName.set(PedroConstants.RIGHT_FRONT);
            config.backRightName.set(PedroConstants.RIGHT_REAR);
        });
        Drivetrain drivetrain = new Mecanum(hardwareMap, mecanumConfig);

        // --- 2. LOCALIZER INITIALIZATION ---
        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
        );
        RevHubIMU imu = new RevHubIMU(orientation);
        imu.initialize(hardwareMap, PedroConstants.IMU_NAME);

        TwoWheelConfig twoWheelConfig = new TwoWheelConfig(config -> {
            config.xPodName.set(PedroConstants.PARALLEL_POD);
            config.yPodName.set(PedroConstants.PERP_POD);

            // 2. Pod Offsets (Distance from robot center in inches)
            config.xPodOffset.set(0.0);
            config.yPodOffset.set(0.0);

            // 3. Encoder Direction Multipliers (1.0 for normal, -1.0 for reversed)
            config.xPodDirection.set(1.0);
            config.yPodDirection.set(1.0);

            // 4. Ticks to Inches Conversion (Inches moved per encoder tick)
            double inchesPerTick = (2.0 * Math.PI) / 8192.0;
            config.forwardTicksToInches.set(inchesPerTick);
            config.strafeTicksToInches.set(inchesPerTick);

            // 5. IMU Connection
            config.imu.set(imu);
        });
        Localizer localizer = new TwoWheelLocalizer(hardwareMap, twoWheelConfig);

        // --- 3. ALGORITHM & FOLLOWER INITIALIZATION ---
        Algorithm algorithm = new Foresight(new ForesightConfig(config -> {}));
        follower = new Follower(localizer, drivetrain, algorithm);
        follower.setPose(startPose);

        // --- 4. PATH GENERATION ---
        drivePath = new AtomicPath(new Line(startPose, targetPose)).linear(startPose, targetPose);

        telemetry.addData("Status", "Hardware and Path Initialized");
        telemetry.update();

        // --- 5. WAIT FOR START & EXECUTION ---
        waitForStart();

        // Command the follower to start driving along the path
        follower.follow(drivePath);

        while (opModeIsActive() && !isStopRequested()) {
            // Must be called in every iteration to process motion calculations
            follower.update();

            // Telemetry output for debugging position and state
            Pose currentPose = follower.pose();
            if (currentPose != null) {
                telemetry.addData("X", currentPose.x());
                telemetry.addData("Y", currentPose.y());
                telemetry.addData("Heading (Deg)", Math.toDegrees(currentPose.heading()));
                telemetry.addData("Is Busy", follower.isBusy());
            }
            telemetry.update();
        }
    }
}