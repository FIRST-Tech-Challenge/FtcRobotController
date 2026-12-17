package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {

    /*
     * Set this to true only after pasting in your own foresightConfig from the Foresight tuner.
     * While it is false, the autonomous aims and shoots but does not drive any paths.
     */
    public static final boolean TUNED = false;

    // ---- Drivetrain: same names and directions as BioBuzzRobotBase ----
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("left_front_drive");
        c.frontRightName.set("right_front_drive");
        c.backLeftName.set("left_back_drive");
        c.backRightName.set("right_back_drive");

        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    // ---- Localizer: drive encoders + Control Hub IMU ----
    // TODO: match how the Control Hub is mounted. A wrong value here gives a wrong heading.
    static final RevHubOrientationOnRobot HUB_ORIENTATION = new RevHubOrientationOnRobot(
            RevHubOrientationOnRobot.LogoFacingDirection.UP,
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);

    // TODO: check the gearbox and wheel. These are for a 312 RPM goBILDA motor and 104 mm mecanum wheels.
    static final double TICKS_PER_WHEEL_REV = 537.7;
    static final double WHEEL_DIAMETER_IN = 104 / 25.4;

    // TODO: push the robot a measured distance, then set each to (real inches / reported inches).
    static final double FORWARD_CORRECTION = 1.0;
    static final double STRAFE_CORRECTION = 1.0;

    // ---- Path following ----
    // TODO: PLACEHOLDERS from the Pedro docs example robot. Replace the whole block with the
    // Foresight tuner's output, then set TUNED to true.
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward = Controller.proportional(0.3);
        Controller secondaryTranslationalForward = Controller.proportional(0.1);
        Controller primaryTranslationalLateral = Controller.proportional(0.3);
        Controller secondaryTranslationalLateral = Controller.proportional(0.1);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.011));
        c.brake.set(Controller.proportionalFeedforward(0.0087));

        c.headingFeedback.set(Controller.proportional(5.26));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0564, 0.00638));

        c.linearBrakeCoefficients.set(Matrix.diag(0.106, 0.0872));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.00147, 0.00138));

        c.maxAchievableForwardVelocity.set(72.7);
        c.maxAchievableStrafeVelocity.set(52.3);
        c.naturalForwardDeceleration.set(85.0);
        c.naturalStrafeDeceleration.set(104.5);
    });

    public static Drivetrain createDrivetrain(HardwareMap h) {
        return new Mecanum(h, drivetrainConfig);
    }

    public static Localizer createLocalizer(HardwareMap h) {
        double inchesPerTick = Math.PI * WHEEL_DIAMETER_IN / TICKS_PER_WHEEL_REV;
        return new DriveEncoderLocalizer(h, drivetrainConfig, "imu", HUB_ORIENTATION,
                inchesPerTick * FORWARD_CORRECTION, inchesPerTick * STRAFE_CORRECTION);
    }

    /** speedLimit is the top path speed as a fraction (0-1] of the robot's top speed. */
    public static Follower create(HardwareMap h, double speedLimit) {
        foresightConfig.maxPathSpeed.set(speedLimit);
        return new Follower(createLocalizer(h), createDrivetrain(h), new Foresight(foresightConfig));
    }
}
