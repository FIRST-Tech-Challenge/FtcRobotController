package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.LauncherConfig;
import org.firstinspires.ftc.teamcode.RobotConstants;

/*
 * LAUNCHER - flywheel plus the feeder gate in front of it.
 *
 * Works exactly like SimpleShootTest: spinUp() sends PIDF and TARGET_VELOCITY to the motor once,
 * and the motor controller holds that speed by itself. Nothing is re-sent every loop.
 *
 *  - spinUp() / stopFlywheel() / reverse(power)
 *  - spinSeconds() - how long the flywheel has been spinning
 *  - feed() opens the gate / retractFeeder() closes it
 */
public class Launcher implements Subsystem {

    private final HardwareMap hardwareMap;
    private final Telemetry telemetry;

    private DcMotorEx flywheel;
    private Servo feeder;

    private boolean spinning = false;
    private final ElapsedTime spinTimer = new ElapsedTime();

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
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        retractFeeder();
    }

    @Override
    public void update() {
        double velocity = getVelocity();
        double target = spinning ? LauncherConfig.TARGET_VELOCITY : 0;
        telemetry.addData("Flywheel", "%.0f / %.0f ticks/s  (error %.0f)", velocity, target, target - velocity);
        telemetry.addData("Flywheel spin time", "%.1f s", spinSeconds());
    }

    @Override
    public void stop() {
        stopFlywheel();
        retractFeeder();
    }

    /** Sends PIDF and TARGET_VELOCITY once. Does nothing if the flywheel is already spinning. */
    public void spinUp() {
        if (spinning) return;
        flywheel.setVelocityPIDFCoefficients(LauncherConfig.KP, LauncherConfig.KI,
                LauncherConfig.KD, LauncherConfig.KF);
        flywheel.setVelocity(LauncherConfig.TARGET_VELOCITY);
        spinning = true;
        spinTimer.reset();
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

    /** Seconds since spinUp(), or 0 if the flywheel is off. */
    public double spinSeconds() {
        return spinning ? spinTimer.seconds() : 0;
    }

    /** Flywheel speed in ticks/sec. */
    public double getVelocity() {
        return flywheel.getVelocity();
    }

    public void feed() {
        feeder.setPosition(LauncherConfig.FEEDER_FEED_POS);
    }

    public void retractFeeder() {
        feeder.setPosition(LauncherConfig.FEEDER_REST_POS);
    }
}
