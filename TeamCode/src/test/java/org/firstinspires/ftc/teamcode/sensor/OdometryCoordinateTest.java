package org.firstinspires.ftc.teamcode.sensor;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.junit.Test;

import static org.junit.Assert.assertEquals;

public class OdometryCoordinateTest {
    private static final double EPSILON = 1e-9;
    private final MutableTicks forward = new MutableTicks();
    private final MutableTicks strafe = new MutableTicks();
    private double yaw;

    @Test
    public void rightStrafeIncreasesY() {
        Odometry odometry = odometry(1.0);

        strafe.value = 3;
        odometry.updatePosition();

        assertEquals(0.0, odometry.getX(), EPSILON);
        assertEquals(3.0, odometry.getY(), EPSILON);
    }

    @Test
    public void forwardAtPositiveNinetyDegreesMovesTowardFieldNegativeY() {
        Odometry odometry = odometry(1.0);
        odometry.setPosition(0.0, 0.0, Math.toRadians(90.0));

        forward.value = 2;
        odometry.updatePosition();

        assertEquals(0.0, odometry.getX(), EPSILON);
        assertEquals(-2.0, odometry.getY(), EPSILON);
    }

    @Test
    public void pureRotationCompensatesBothPodOffsetsAcrossImuWraparound() {
        double oldForwardOffset = Constants.ODO_FORWARD_Y_OFFSET;
        double oldStrafeOffset = Constants.ODO_STRAFE_X_OFFSET;
        try {
            Constants.ODO_FORWARD_Y_OFFSET = -5.0;
            Constants.ODO_STRAFE_X_OFFSET = -2.0;
            yaw = Math.PI - 0.1;
            Odometry odometry = odometry(0.1);

            // Turning +0.2 rad moves the left forward pod backward and the rear strafe pod right.
            forward.value = -10;
            strafe.value = 4;
            yaw = -Math.PI + 0.1;
            odometry.updatePosition();

            assertEquals(0.0, odometry.getX(), EPSILON);
            assertEquals(0.0, odometry.getY(), EPSILON);
            assertEquals(0.2, odometry.getHeading(), EPSILON);
        } finally {
            Constants.ODO_FORWARD_Y_OFFSET = oldForwardOffset;
            Constants.ODO_STRAFE_X_OFFSET = oldStrafeOffset;
        }
    }

    @Test
    public void resettingPoseRebasesBothPodReadingsAndYaw() {
        Odometry odometry = odometry(1.0);
        forward.value = 35;
        strafe.value = -12;
        yaw = 1.2;

        odometry.resetPosition();
        forward.value += 2;
        strafe.value += 3;
        odometry.updatePosition();

        assertEquals(2.0, odometry.getX(), EPSILON);
        assertEquals(3.0, odometry.getY(), EPSILON);
        assertEquals(0.0, odometry.getHeading(), EPSILON);
    }

    private Odometry odometry(double inchesPerTick) {
        return new Odometry(
                new Encoder(forward, inchesPerTick),
                new Encoder(strafe, inchesPerTick),
                () -> yaw);
    }

    private static final class MutableTicks implements Encoder.TickSource {
        int value;

        @Override
        public int getTicks() {
            return value;
        }
    }
}
