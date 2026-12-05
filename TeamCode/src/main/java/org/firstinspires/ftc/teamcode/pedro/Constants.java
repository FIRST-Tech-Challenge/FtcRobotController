package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
    c.frontLeftName.set("LF");
    c.frontRightName.set("RF");
    c.backLeftName.set("LB");
    c.backRightName.set("RB");
    c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
    c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
    c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
    c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
});

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-0.055012426038426675);
        c.yPodOffset.set(-0.029660683917248343);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3679816443700196);
                Controller secondaryTranslationalForward = Controller.proportional(0.13595938494409415);
                Controller primaryTranslationalLateral = Controller.proportional(0.6090827763458788);
                Controller secondaryTranslationalLateral = Controller.proportional(0.22503981086827746);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01236008209684724));
                c.brake.set(Controller.proportionalFeedforward(0.010506069782320153));

                c.headingFeedback.set(Controller.proportional(6.697465359881141));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05949332439415934, 0.007697800328713264));

                c.linearBrakeCoefficients.set(Matrix.diag(0.11187949346686407, 0.0389925317716509));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014148658438780063, 0.0024825352939941495));

                c.maxAchievableForwardVelocity.set(71.18907266544389);
                c.maxAchievableStrafeVelocity.set(51.37930595458291);
                c.naturalForwardDeceleration.set(33.01911102186123);
                c.naturalStrafeDeceleration.set(70.99831585511694);
            }
    );

    public static Follower create(HardwareMap h) {

        // return new Follower(Drivetrain, Localizer, Foresight);
        return null;
    }
}