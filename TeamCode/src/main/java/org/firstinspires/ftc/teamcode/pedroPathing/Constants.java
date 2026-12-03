package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.Encoder;
import com.pedropathing.ftc.localization.constants.TwoWheelConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.teamcode.sensor.RobotIMU;

/**
 * Pedro Pathing configuration backed by the project's shared robot constants.
 *
 * <p>The previous Quickstart placeholder supplied neither a drivetrain nor a localizer, so
 * {@link FollowerBuilder#build()} produced a follower with null hardware dependencies. Keep the
 * hardware names, directions, pod geometry and nominal encoder conversion in
 * {@link org.firstinspires.ftc.teamcode.utils.Constants}; this class adapts those values to Pedro's
 * FTC 2.1.2 configuration types.
 *
 * <p>The reused odometry values are only safe starting points. Run the Pedro localization and
 * velocity tuners on the physical robot before following a competition path.
 */
public class Constants {
    public static FollowerConstants followerConstants = new FollowerConstants();

    public static MecanumConstants driveConstants = new MecanumConstants();

    public static TwoWheelConstants localizerConstants = new TwoWheelConstants();

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1);

    public static Follower createFollower(HardwareMap hardwareMap) {
        validateSharedConfiguration(hardwareMap);
        syncSharedConfiguration();
        validateHardwareMap(hardwareMap);

        try {
            return new FollowerBuilder(followerConstants, hardwareMap)
                    .mecanumDrivetrain(driveConstants)
                    .twoWheelLocalizer(localizerConstants)
                    .pathConstraints(pathConstraints)
                    .build();
        } catch (RuntimeException exception) {
            throw new IllegalStateException(
                    "Pedro follower initialization failed. Verify the four drive motors and "
                            + "the two odometry encoder ports and Hub IMU in the Robot Controller configuration, "
                            + "then tune the Pedro constants on the physical robot.",
                    exception);
        }
    }

    /** Copies the live, shared hardware values into Pedro immediately before follower creation. */
    private static void syncSharedConfiguration() {
        driveConstants
                .leftFrontMotorName(org.firstinspires.ftc.teamcode.utils.Constants.FL_NAME)
                .leftRearMotorName(org.firstinspires.ftc.teamcode.utils.Constants.RL_NAME)
                .rightFrontMotorName(org.firstinspires.ftc.teamcode.utils.Constants.FR_NAME)
                .rightRearMotorName(org.firstinspires.ftc.teamcode.utils.Constants.RR_NAME)
                .leftFrontMotorDirection(motorDirection(
                        org.firstinspires.ftc.teamcode.utils.Constants.FL_REVERSED))
                .leftRearMotorDirection(motorDirection(
                        org.firstinspires.ftc.teamcode.utils.Constants.RL_REVERSED))
                .rightFrontMotorDirection(motorDirection(
                        org.firstinspires.ftc.teamcode.utils.Constants.FR_REVERSED))
                .rightRearMotorDirection(motorDirection(
                        org.firstinspires.ftc.teamcode.utils.Constants.RR_REVERSED))
                .maxPower(org.firstinspires.ftc.teamcode.utils.Constants.MAX_MOTOR_POWER)
                .useBrakeModeInTeleOp(true);

        double inchesPerTick =
                org.firstinspires.ftc.teamcode.utils.Constants.odoInchesPerTick();
        localizerConstants
                .forwardTicksToInches(inchesPerTick)
                .strafeTicksToInches(inchesPerTick)
                // Pedro 2.1.2 subtracts forwardPodY * heading delta, so right is positive here.
                .forwardPodY(org.firstinspires.ftc.teamcode.utils.Constants.ODO_FORWARD_Y_OFFSET)
                .strafePodX(org.firstinspires.ftc.teamcode.utils.Constants.ODO_STRAFE_X_OFFSET)
                .forwardEncoder_HardwareMapName(
                        org.firstinspires.ftc.teamcode.utils.Constants.ODO_FORWARD_NAME)
                .strafeEncoder_HardwareMapName(
                        org.firstinspires.ftc.teamcode.utils.Constants.ODO_STRAFE_NAME)
                .forwardEncoderDirection(encoderDirection(
                        org.firstinspires.ftc.teamcode.utils.Constants.ODO_FORWARD_REVERSED))
                // Pedro measures strafe left, while the project measures strafe right.
                .strafeEncoderDirection(encoderDirection(
                        !org.firstinspires.ftc.teamcode.utils.Constants.ODO_STRAFE_REVERSED))
                .IMU_HardwareMapName(org.firstinspires.ftc.teamcode.utils.Constants.IMU_NAME)
                .IMU_Orientation(RobotIMU.hubOrientation());
    }

    private static void validateSharedConfiguration(HardwareMap hardwareMap) {
        if (hardwareMap == null) {
            throw new IllegalArgumentException("Pedro requires a non-null HardwareMap");
        }
        if (followerConstants == null || driveConstants == null
                || localizerConstants == null || pathConstraints == null) {
            throw new IllegalStateException("Pedro constants objects must not be null");
        }

        requireName(org.firstinspires.ftc.teamcode.utils.Constants.FL_NAME, "FL_NAME");
        requireName(org.firstinspires.ftc.teamcode.utils.Constants.FR_NAME, "FR_NAME");
        requireName(org.firstinspires.ftc.teamcode.utils.Constants.RL_NAME, "RL_NAME");
        requireName(org.firstinspires.ftc.teamcode.utils.Constants.RR_NAME, "RR_NAME");
        requireName(org.firstinspires.ftc.teamcode.utils.Constants.ODO_FORWARD_NAME,
                "ODO_FORWARD_NAME");
        requireName(org.firstinspires.ftc.teamcode.utils.Constants.ODO_STRAFE_NAME,
                "ODO_STRAFE_NAME");
        requireName(org.firstinspires.ftc.teamcode.utils.Constants.IMU_NAME, "IMU_NAME");

        requirePositiveFinite(
                org.firstinspires.ftc.teamcode.utils.Constants.ODO_TICKS_PER_REVOLUTION,
                "ODO_TICKS_PER_REVOLUTION");
        requirePositiveFinite(
                org.firstinspires.ftc.teamcode.utils.Constants.ODO_WHEEL_DIAMETER,
                "ODO_WHEEL_DIAMETER");

        double maxPower = org.firstinspires.ftc.teamcode.utils.Constants.MAX_MOTOR_POWER;
        if (!Double.isFinite(maxPower) || maxPower <= 0.0 || maxPower > 1.0) {
            throw new IllegalStateException("MAX_MOTOR_POWER must be in (0, 1]");
        }
        if (!Double.isFinite(org.firstinspires.ftc.teamcode.utils.Constants.ODO_FORWARD_Y_OFFSET)
                || !Double.isFinite(org.firstinspires.ftc.teamcode.utils.Constants.ODO_STRAFE_X_OFFSET)) {
            throw new IllegalStateException("Odometry pod offsets must be finite");
        }
    }

    /** Checks all devices up front so an invalid configuration fails before Pedro mutates motors. */
    private static void validateHardwareMap(HardwareMap hardwareMap) {
        requireMotor(hardwareMap, org.firstinspires.ftc.teamcode.utils.Constants.FL_NAME,
                "front-left drive motor");
        requireMotor(hardwareMap, org.firstinspires.ftc.teamcode.utils.Constants.FR_NAME,
                "front-right drive motor");
        requireMotor(hardwareMap, org.firstinspires.ftc.teamcode.utils.Constants.RL_NAME,
                "rear-left drive motor");
        requireMotor(hardwareMap, org.firstinspires.ftc.teamcode.utils.Constants.RR_NAME,
                "rear-right drive motor");
        requireMotor(hardwareMap, localizerConstants.forwardEncoder_HardwareMapName,
                "forward odometry encoder");
        requireMotor(hardwareMap, localizerConstants.strafeEncoder_HardwareMapName,
                "strafe odometry encoder");
        hardwareMap.get(IMU.class, localizerConstants.IMU_HardwareMapName);
    }

    private static void requireMotor(HardwareMap hardwareMap, String name, String description) {
        try {
            hardwareMap.get(DcMotorEx.class, name);
        } catch (RuntimeException exception) {
            throw new IllegalStateException(
                    "Pedro " + description + " '" + name
                            + "' is missing or is not configured as a DcMotorEx",
                    exception);
        }
    }

    private static void requireName(String value, String fieldName) {
        if (value == null || value.trim().isEmpty()) {
            throw new IllegalStateException(fieldName + " must not be blank");
        }
    }

    private static void requirePositiveFinite(double value, String fieldName) {
        if (!Double.isFinite(value) || value <= 0.0) {
            throw new IllegalStateException(fieldName + " must be finite and greater than zero");
        }
    }

    private static DcMotorSimple.Direction motorDirection(boolean reversed) {
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    private static double encoderDirection(boolean reversed) {
        return reversed ? Encoder.REVERSE : Encoder.FORWARD;
    }
}
