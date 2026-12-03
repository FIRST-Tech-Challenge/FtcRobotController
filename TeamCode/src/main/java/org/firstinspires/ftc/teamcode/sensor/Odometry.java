package org.firstinspires.ftc.teamcode.sensor;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

import java.util.function.DoubleSupplier;

/**
 * Two-wheel odometry using one forward pod, one strafe pod, and REV Hub yaw.
 *
 * <p>Coordinates are in inches, with +X forward and +Y right at zero heading.
 * Heading is in radians, counterclockwise-positive.
 */
public class Odometry {
    private final Encoder forwardWheel;
    private final Encoder strafeWheel;
    private final DoubleSupplier imuHeadingRadians;

    private double currentX;
    private double currentY;
    private double currentHeading;

    private double previousForwardInches;
    private double previousStrafeInches;
    private double previousImuHeading;

    public Odometry(HardwareMap hardwareMap) {
        this(
                makeEncoder(hardwareMap, Constants.ODO_FORWARD_NAME, Constants.ODO_FORWARD_REVERSED),
                makeEncoder(hardwareMap, Constants.ODO_STRAFE_NAME, Constants.ODO_STRAFE_REVERSED),
                new RobotIMU(hardwareMap)::getHeadingRadians);
    }

    /** Builds odometry from explicit pods and a CCW-positive yaw source in radians. */
    public Odometry(Encoder forwardWheel, Encoder strafeWheel, DoubleSupplier imuHeadingRadians) {
        this.forwardWheel = forwardWheel;
        this.strafeWheel = strafeWheel;
        this.imuHeadingRadians = imuHeadingRadians;
        resetPosition();
    }

    private static Encoder makeEncoder(HardwareMap hardwareMap, String name, boolean reversed) {
        DcMotor motor = hardwareMap.get(DcMotor.class, name);
        Encoder encoder = new Encoder(() -> {
            int ticks = motor.getCurrentPosition();
            // Undo the SDK's drive-motor direction so both localizers use the same pod direction.
            return motor.getDirection() == DcMotorSimple.Direction.REVERSE ? -ticks : ticks;
        }, Constants.odoInchesPerTick());
        encoder.setReversed(reversed);
        return encoder;
    }

    /** Updates the pose from the latest pod and IMU readings. */
    public void updatePosition() {
        double forwardInches = forwardWheel.getInches();
        double strafeInches = strafeWheel.getInches();
        double imuHeading = imuHeadingRadians.getAsDouble();
        double deltaHeading = wrapRadians(imuHeading - previousImuHeading);

        // A CCW turn moves a pod on the right forward and a pod ahead of center to the left.
        double forward = forwardInches - previousForwardInches
                - Constants.ODO_FORWARD_Y_OFFSET * deltaHeading;
        double strafe = strafeInches - previousStrafeInches
                + Constants.ODO_STRAFE_X_OFFSET * deltaHeading;

        // Integrate the robot-relative twist over the turn, using the midpoint heading.
        double halfTurn = deltaHeading / 2.0;
        double scale = halfTurn == 0.0 ? 1.0 : Math.sin(halfTurn) / halfTurn;
        double midHeading = currentHeading + halfTurn;
        double cos = Math.cos(midHeading);
        double sin = Math.sin(midHeading);
        currentX += scale * (forward * cos + strafe * sin);
        currentY += scale * (-forward * sin + strafe * cos);
        currentHeading = wrapRadians(currentHeading + deltaHeading);

        previousForwardInches = forwardInches;
        previousStrafeInches = strafeInches;
        previousImuHeading = imuHeading;
    }

    public double getX() {
        return currentX;
    }

    public double getY() {
        return currentY;
    }

    /** @return heading in radians. */
    public double getHeading() {
        return currentHeading;
    }

    /** @return heading in degrees. */
    public double getHeadingDegrees() {
        return Math.toDegrees(currentHeading);
    }

    public double getForwardPodInches() {
        return previousForwardInches;
    }

    public double getStrafePodInches() {
        return previousStrafeInches;
    }

    public void resetPosition() {
        setPosition(0.0, 0.0, 0.0);
    }

    /** Sets the pose in inches and radians, using the current sensor readings as the baseline. */
    public void setPosition(double x, double y, double heading) {
        currentX = x;
        currentY = y;
        currentHeading = wrapRadians(heading);
        previousForwardInches = forwardWheel.getInches();
        previousStrafeInches = strafeWheel.getInches();
        previousImuHeading = imuHeadingRadians.getAsDouble();
    }

    private static double wrapRadians(double radians) {
        return Math.toRadians(MathUtils.normalizeAngle(Math.toDegrees(radians)));
    }
}
