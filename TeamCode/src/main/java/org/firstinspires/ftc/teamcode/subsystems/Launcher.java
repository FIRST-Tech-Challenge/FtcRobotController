package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.LauncherConfig;
import org.firstinspires.ftc.teamcode.RobotConstants;

/*
 * LAUNCHER - flywheel plus the feeder that pushes a piece into it.
 *
 * The flywheel holds a target velocity (ticks/sec) using the motor controller's PIDF.
 * KP..KF and TARGET_VELOCITY are in LauncherConfig and match MainTeleOpBase.
 *
 *  - spinUp() / stopFlywheel() / reverse(power)
 *  - isReady() - flywheel within VELOCITY_TOLERANCE of the target
 *  - feed() / retractFeeder()
 */
public class Launcher implements Subsystem {

    private final HardwareMap hardwareMap;
    private final Telemetry telemetry;

    private DcMotorEx flywheel;
    private Servo feeder;

    private boolean spinning = false;

    public Launcher(HardwareMap hardwareMap, Telemetry telemetry) {
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;
    }

    @Override
    public void init() {
        flywheel = hardwareMap.get(DcMotorEx.class, RobotConstants.LAUNCHER_MOTOR);
        feeder = hardwareMap.get(Servo.class, RobotConstants.FEEDER_SERVO);

        flywheel.setDirection(RobotConstants.LAUNCHER_MOTOR_DIRECTION);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // Coast when stopped, like teleop. The hub keeps the last OpMode's setting otherwise.
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        applyPidf();

        retractFeeder();
    }

    @Override
    public void update() {
        // Every loop, same as teleop, so Dashboard changes to PIDF or velocity take effect right away.
        applyPidf();
        if (spinning) flywheel.setVelocity(LauncherConfig.TARGET_VELOCITY);

        double velocity = getVelocity();
        double target = spinning ? LauncherConfig.TARGET_VELOCITY : 0;
        telemetry.addData("Flywheel", "%.0f / %.0f ticks/s  (error %.0f)", velocity, target, target - velocity);
        telemetry.addData("Flywheel ready", isReady());
        telemetry.addData("Feeder pos", "%.2f", feeder.getPosition());
    }

    @Override
    public void stop() {
        stopFlywheel();
        retractFeeder();
    }

    /** Spin the flywheel to the target velocity and keep it there. */
    public void spinUp() {
        spinning = true;
        flywheel.setVelocity(LauncherConfig.TARGET_VELOCITY);
    }

    public void stopFlywheel() {
        spinning = false;
        flywheel.setPower(0);
    }

    /** Runs the flywheel backward to clear a stuck ball. */
    public void reverse(double power) {
        spinning = false;
        flywheel.setPower(-Math.abs(power));
    }

    /** Flywheel speed in ticks/sec. */
    public double getVelocity() {
        return flywheel.getVelocity();
    }

    public boolean isReady() {
        return spinning
                && Math.abs(getVelocity() - LauncherConfig.TARGET_VELOCITY) < LauncherConfig.VELOCITY_TOLERANCE;
    }

    public void feed() {
        feeder.setPosition(LauncherConfig.FEEDER_FEED_POS);
    }

    public void retractFeeder() {
        feeder.setPosition(LauncherConfig.FEEDER_REST_POS);
    }

    private void applyPidf() {
        flywheel.setVelocityPIDFCoefficients(LauncherConfig.KP, LauncherConfig.KI,
                LauncherConfig.KD, LauncherConfig.KF);
    }
}
