package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.Algorithm;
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
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

public class Constants19376 {
    public static Follower createFollower(HardwareMap hardwareMap) {
        MecanumConfig mecanumConfig = new MecanumConfig(config -> {
            config.frontLeftName.set(PedroConstants.LEFT_FRONT);
            config.backLeftName.set(PedroConstants.LEFT_REAR);
            config.frontRightName.set(PedroConstants.RIGHT_FRONT);
            config.backRightName.set(PedroConstants.RIGHT_REAR);
            config.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            config.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            config.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
            config.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        });

        Drivetrain drivetrain = new Mecanum(hardwareMap, mecanumConfig);

        PinpointConfig pinpointConfig = new PinpointConfig(config -> {
            config.name.set("pinpoint");
            config.xPodOffset.set(-162.0);
            config.yPodOffset.set(-40.0);
            config.offsetUnits.set(DistanceUnit.MM);
            config.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            config.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        });

        Localizer localizer = new PinpointLocalizer(hardwareMap, pinpointConfig);

        Algorithm algorithm = new Foresight(new ForesightConfig(config -> {
            // Basic structural rules
            config.brakeAggression.set(1.0);
            config.maxBrakingPower.set(0.2);
            config.maxAccelerationConstraint.set(ForesightConfig.Constraint.NONE);
            config.maxVelocityConstraint.set(ForesightConfig.Constraint.NONE);
            config.maxDecelerationConstraint.set(ForesightConfig.Constraint.NONE);
            config.coastDownToVelocity.set(0.0);

            // Max velocities & natural decelerations
            config.maxAchievableForwardVelocity.set(40.0);
            config.maxAchievableStrafeVelocity.set(30.0);
            config.naturalForwardDeceleration.set(85.0);
            config.naturalStrafeDeceleration.set(104.0);

            // Initial driving feedback control & feedforward
            config.forwardTranslational.set(Controller.proportional(0.3));
            config.strafeTranslational.set(Controller.proportional(0.3));
            config.headingFeedback.set(Controller.proportional(0.3));
            config.coast.set(Controller.proportionalFeedforward(0.01));
            config.brake.set(Controller.proportionalFeedforward(0.01));

            // REQUIRED: Brake coefficients (Fixes the IllegalStateException)
            config.headingBrakeCoefficients.set(Vector2D.cartesian(0.05, 0.005));
            config.linearBrakeCoefficients.set(Matrix.diag(0.1, 0.08));
            config.quadraticBrakeCoefficients.set(Matrix.diag(0.001, 0.001));

            // Path completion constraints
            config.parametricTConstraint.set(0.025);
            config.velocityConstraint.set(0.1);
            config.translationalConstraint.set(0.1);
            config.headingConstraint.set(Math.toRadians(1.0));
        }));

        return new Follower(localizer, drivetrain, algorithm);
    }
}