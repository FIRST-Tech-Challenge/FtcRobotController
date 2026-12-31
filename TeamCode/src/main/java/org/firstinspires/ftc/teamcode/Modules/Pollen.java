
package org.firstinspires.ftc.teamcode.Modules;

import static org.firstinspires.ftc.teamcode.Modules.RobotConfig.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Pollen {

    private final DcMotorEx pollenMotor1;
    private final DcMotorEx pollenMotor2;
    private final Servo pollenGateServo;

    private double targetTPS = POLLEN_FLYWHEEL_VELOCITY;

    // PID coefficients
    private static final double KP = POLLEN_P;
    private static final double KI = POLLEN_I;
    private static final double KD = POLLEN_D;

    // Feedforward coefficients
    private static final double KS = POLLEN_KS;
    private static final double KV = POLLEN_KV;

    // Controller variables
    private double integral = 0.0;
    private double previousError = 0.0;
    private long previousTime = 0;

    private boolean enabled = false;

    public Pollen(HardwareMap hardwareMap) {

        // Map both flywheel motors
        pollenMotor1 = hardwareMap.get(
                DcMotorEx.class,
                "pollenMotor1"
        );

        pollenMotor2 = hardwareMap.get(
                DcMotorEx.class,
                "pollenMotor2"
        );

        // Gate is optional until installed/configured
        pollenGateServo = hardwareMap.tryGet(
                Servo.class,
                "pollenGateServo"
        );

        // Motor directions
        pollenMotor1.setDirection(
                DcMotor.Direction.FORWARD
        );

        pollenMotor2.setDirection(
                DcMotor.Direction.REVERSE
        );

        // Configure both motors
        pollenMotor1.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        pollenMotor2.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        pollenMotor1.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        pollenMotor2.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        pollenMotor1.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        pollenMotor2.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        closeGate();
    }

    // Main update function
    public void update() {
        updateFlywheel();
    }

    // Flywheel controller
    private void updateFlywheel() {

        if (!enabled) {
            return;
        }

        long currentTime = System.nanoTime();

        if (previousTime == 0) {
            previousTime = currentTime;
            return;
        }

        double dt = (currentTime - previousTime) / 1e9;
        previousTime = currentTime;

        if (dt <= 0 || dt > 0.5) {
            dt = 0.02;
        }

        // Read velocity from motor 1
        double measuredTPS = pollenMotor1.getVelocity();

        double error = targetTPS - measuredTPS;

        integral += error * dt;

        double derivative = (error - previousError) / dt;
        previousError = error;

        // Feedforward
        double feedforward =
                Math.signum(targetTPS) * KS
                        + KV * targetTPS;

        // PID correction
        double pid =
                KP * error
                        + KI * integral
                        + KD * derivative;

        double power = feedforward + pid;

        power = Math.max(-1.0, Math.min(1.0, power));

        // Apply the same power to both motors
        pollenMotor1.setPower(power);
        pollenMotor2.setPower(power);
    }

    // Full shooting speed
    private void shooterFullPower() {

        targetTPS = POLLEN_FLYWHEEL_VELOCITY;
        enabled = true;
    }

    // Passive speed
    private void shooterPassivePower() {

        targetTPS = POLLEN_FLYWHEEL_VELOCITY * 0.75;
        enabled = true;
    }

    // Check if pollen shooter is ready
    public boolean isPollenReady() {

        double requiredVelocity =
                Math.abs(targetTPS) * SHOOTER_FULL_POWER_THRESHOLD;

        return Math.abs(pollenMotor1.getVelocity())
                >= requiredVelocity;
    }

    // Shoot pollen
    public void shootPollen() {

        shooterFullPower();

        if (isPollenReady()) {
            openGate();
        } else {
            closeGate();
        }
    }

    // Stop shooting, maintain passive speed
    public void stopShooting() {

        closeGate();

        shooterPassivePower();
    }

    // Completely stop both motors
    public void stopFlywheel() {

        enabled = false;

        pollenMotor1.setPower(0);
        pollenMotor2.setPower(0);

        integral = 0;
        previousError = 0;
        previousTime = 0;

        closeGate();
    }

    // Gate controls
    private void openGate() {
        if (pollenGateServo != null) {
            pollenGateServo.setPosition(
                    POLLEN_GATE_SERVO_OPEN_POSITION
            );
        }
    }

    private void closeGate() {
        if (pollenGateServo != null) {
            pollenGateServo.setPosition(
                    POLLEN_GATE_SERVO_CLOSED_POSITION
            );
        }
    }
}
