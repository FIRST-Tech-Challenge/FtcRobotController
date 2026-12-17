package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/*
 * Tracks the robot with the four mecanum drive encoders plus the Control Hub IMU for heading.
 * Pedro Pathing 3 has no built-in drive encoder localizer, so this fills that gap.
 *
 * Wheel slip makes this drift, mostly when strafing or after a collision. To switch to odometry
 * pods later, only Constants.createLocalizer() has to change.
 */
public class DriveEncoderLocalizer implements Localizer {
    private final DcMotorEx frontLeft, frontRight, backLeft, backRight;
    private final IMU imu;
    private final double forwardInchesPerTick;
    private final double strafeInchesPerTick;

    private int lastFL, lastFR, lastBL, lastBR;
    private double lastYaw;
    private long lastNanos;
    private MotionState state = MotionState.zero();

    public DriveEncoderLocalizer(HardwareMap map, MecanumConfig drive, String imuName,
                                 RevHubOrientationOnRobot hubOrientation,
                                 double forwardInchesPerTick, double strafeInchesPerTick) {
        frontLeft = motor(map, drive.frontLeftName.get(), drive.frontLeftDirection.get());
        frontRight = motor(map, drive.frontRightName.get(), drive.frontRightDirection.get());
        backLeft = motor(map, drive.backLeftName.get(), drive.backLeftDirection.get());
        backRight = motor(map, drive.backRightName.get(), drive.backRightDirection.get());
        this.forwardInchesPerTick = forwardInchesPerTick;
        this.strafeInchesPerTick = strafeInchesPerTick;

        imu = map.get(IMU.class, imuName);
        imu.initialize(new IMU.Parameters(hubOrientation));
        reset();
    }

    private static DcMotorEx motor(HardwareMap map, String name, DcMotorSimple.Direction direction) {
        DcMotorEx motor = map.get(DcMotorEx.class, name);
        motor.setDirection(direction); // encoder counts follow the motor direction
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // Pedro sets raw power; the encoders still count
        return motor;
    }

    private double yaw() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    @Override
    public void update() {
        int fl = frontLeft.getCurrentPosition();
        int fr = frontRight.getCurrentPosition();
        int bl = backLeft.getCurrentPosition();
        int br = backRight.getCurrentPosition();
        double yaw = yaw();
        long now = System.nanoTime();

        int dFL = fl - lastFL, dFR = fr - lastFR, dBL = bl - lastBL, dBR = br - lastBR;
        double dt = (now - lastNanos) / 1e9;

        // Movement since the last update, in the robot's own frame: x = forward, y = left.
        Twist moved = new Twist(
                (dFL + dFR + dBL + dBR) / 4.0 * forwardInchesPerTick,
                (-dFL + dFR + dBL - dBR) / 4.0 * strafeInchesPerTick,
                Angle.normalizeSigned(yaw - lastYaw));

        Pose pose = state.pose().exp(moved);
        state = MotionState.ofTwist(pose, dt > 0 ? moved.times(1.0 / dt) : Twist.zero());

        lastFL = fl;
        lastFR = fr;
        lastBL = bl;
        lastBR = br;
        lastYaw = yaw;
        lastNanos = now;
    }

    @Override
    public void setPose(Pose pose) {
        state = state.withPose(pose);
    }

    @Override
    public MotionState state() {
        return state;
    }

    @Override
    public void reset() {
        state = MotionState.zero();
        lastFL = frontLeft.getCurrentPosition();
        lastFR = frontRight.getCurrentPosition();
        lastBL = backLeft.getCurrentPosition();
        lastBR = backRight.getCurrentPosition();
        lastYaw = yaw();
        lastNanos = System.nanoTime();
    }
}
