package org.firstinspires.ftc.teamcode.sensor;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.utils.Constants;

/**
 * Wrapper around the Control/Expansion Hub built-in IMU (BNO055 / BHI260).
 *
 * <p>Exposes the robot's yaw (heading) and a {@link #reset()} that zeroes the current
 * heading. Hub orientation is read from {@link Constants#IMU_LOGO_DIRECTION} and
 * {@link Constants#IMU_USB_DIRECTION} so it can be configured without code changes.
 */
public class RobotIMU {
    private final IMU imu;

    public RobotIMU(HardwareMap hardwareMap) {
        this(hardwareMap, Constants.IMU_NAME);
    }

    public RobotIMU(HardwareMap hardwareMap, String name) {
        imu = hardwareMap.get(IMU.class, name);
        imu.initialize(new IMU.Parameters(hubOrientation()));
    }

    /** Returns the shared Hub orientation for odometry and field-centric drive. */
    public static RevHubOrientationOnRobot hubOrientation() {
        return new RevHubOrientationOnRobot(
                logoDirection(Constants.IMU_LOGO_DIRECTION),
                usbDirection(Constants.IMU_USB_DIRECTION));
    }

    /** @return heading in degrees, CCW-positive, normalized to [-180, 180). */
    public double getHeadingDegrees() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    /** @return heading in radians, CCW-positive. */
    public double getHeadingRadians() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    /** Zeroes the yaw so the current orientation becomes 0. */
    public void reset() {
        imu.resetYaw();
    }

    private static RevHubOrientationOnRobot.LogoFacingDirection logoDirection(String name) {
        return RevHubOrientationOnRobot.LogoFacingDirection.valueOf(name.trim().toUpperCase());
    }

    private static RevHubOrientationOnRobot.UsbFacingDirection usbDirection(String name) {
        return RevHubOrientationOnRobot.UsbFacingDirection.valueOf(name.trim().toUpperCase());
    }
}
