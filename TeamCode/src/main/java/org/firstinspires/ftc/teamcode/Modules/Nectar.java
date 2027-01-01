
package org.firstinspires.ftc.teamcode.Modules;

import static org.firstinspires.ftc.teamcode.Modules.RobotConfig.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Nectar {

    private final DcMotorEx nectarMotor1;
    private final Servo nectarGateServo;

    private double targetTPS = NECTAR_FLYWHEEL_VELOCITY;

    // PID coefficients
    private static final double KP = NECTAR_P;
    private static final double KI = NECTAR_I;
    private static final double KD = NECTAR_D;

    // Feedforward coefficients
    private static final double KS = NECTAR_KS;
    private static final double KV = NECTAR_KV;

    // Controller variables
    private double integral = 0.0;
    private double previousError = 0.0;
    private long previousTime = 0;

    private boolean enabled = false;

    public Nectar(HardwareMap hardwareMap) {

        nectarMotor1 = hardwareMap.get(
                DcMotorEx.class,
                "nectarMotor1"
        );

        nectarGateServo = hardwareMap.tryGet(
                Servo.class,
                "nectarGateServo"
        );

        // Motor direction
        nectarMotor1.setDirection(
                DcMotor.Direction.FORWARD
        );

        // Configure motor
        nectarMotor1.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        nectarMotor1.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        nectarMotor1.setZeroPowerBehavior(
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

        // Use absolute velocity because
        // Nectar's encoder reads negative when shooting forward.
        double measuredTPS = Math.abs(
                nectarMotor1.getVelocity()
        );

        double targetSpeed = Math.abs(targetTPS);

        // Calculate error
        double error = targetSpeed - measuredTPS;

        integral += error * dt;

        double derivative =
                (error - previousError) / dt;

        previousError = error;

        // Feedforward
        double feedforward =
                KS + KV * targetSpeed;

        // PID correction
        double pid =
                KP * error
                        + KI * integral
                        + KD * derivative;

        // Positive power produces forward shooting direction
        double power = feedforward + pid;

        power = Math.max(
                0.0,
                Math.min(1.0, power)
        );

        nectarMotor1.setPower(power);
    }

    // Full shooting speed
    private void shooterFullPower() {

        targetTPS = NECTAR_FLYWHEEL_VELOCITY;
        enableFlywheel();
    }

    // Passive speed
    private void shooterPassivePower() {

        targetTPS = NECTAR_FLYWHEEL_VELOCITY * 0.75;
        enableFlywheel();
    }

    // Enable and initialize controller
    private void enableFlywheel() {

        if (!enabled) {
            integral = 0.0;
            previousError = 0.0;
            previousTime = 0;
        }

        enabled = true;
    }

    // Check if Nectar is ready
    public boolean isNectarReady() {

        double requiredVelocity =
                Math.abs(targetTPS)
                        * SHOOTER_FULL_POWER_THRESHOLD;

        return Math.abs(nectarMotor1.getVelocity())
                >= requiredVelocity;
    }

    // Shoot Nectar
    public void shootNectar() {

        shooterFullPower();

        if (isNectarReady()) {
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

    // Completely stop motor
    public void stopFlywheel() {

        enabled = false;

        nectarMotor1.setPower(0);

        integral = 0.0;
        previousError = 0.0;
        previousTime = 0;

        closeGate();
    }

    // Gate controls
    private void openGate() {

        if (nectarGateServo != null) {
            nectarGateServo.setPosition(
                    NECTAR_GATE_SERVO_OPEN_POSITION
            );
        }
    }

    private void closeGate() {

        if (nectarGateServo != null) {
            nectarGateServo.setPosition(
                    NECTAR_GATE_SERVO_CLOSED_POSITION
            );
        }
    }
}
