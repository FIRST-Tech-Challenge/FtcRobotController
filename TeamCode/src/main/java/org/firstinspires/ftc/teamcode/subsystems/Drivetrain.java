package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class Drivetrain {
    private DcMotor frontLeftDrive;
    private DcMotor frontRightDrive;
    private DcMotor backLeftDrive;
    private DcMotor backRightDrive;

    private IMU imu;

    /**
     *
     * @param hardwareMap - Parameter of hardware map to pass into
     */

    // Constructor
    public Drivetrain(HardwareMap hardwareMap) {
        frontLeftDrive = hardwareMap.get(DcMotor.class, "FrontLeftDrive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "FrontRightDrive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "BackLeftDrive");
        backRightDrive = hardwareMap.get(DcMotor.class, "BackRightDrive");

        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
    }

    // Sample code

    /**
     * @param forward - left joystick vertical for driving forward or backward
     * @param right - left joystick horizontal for strafing
     * @param rotate - right joystick horizontal for turning
     */

    // Thanks to FTC16072 for sharing this code!!

    public void drive(double forward, double right, double rotate) {
        // Mecanum wheel calculations
        double frontLeftPower = forward + right + rotate;
        double frontRightPower = forward - right - rotate;
        double backLeftPower = forward - right + rotate;
        double backRightPower = forward + right - rotate;

        // Find the highest power
        double maxPower = Math.max(1.0,
                Math.max(
                        Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                        Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))
                )
        );

        double maxSpeed = 1.0;

        // Apply power to all four motors
        frontLeftDrive.setPower((frontLeftPower / maxPower) * maxSpeed);
        frontRightDrive.setPower((frontRightPower / maxPower) * maxSpeed);
        backLeftDrive.setPower((backLeftPower / maxPower) * maxSpeed);
        backRightDrive.setPower((backRightPower / maxPower) * maxSpeed);
    }
}
