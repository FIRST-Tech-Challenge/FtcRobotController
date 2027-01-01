
package org.firstinspires.ftc.teamcode.Testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
@TeleOp(name = "Nectar Flywheel PID Test")
public class FlywheelVelocityPIDTest extends LinearOpMode {

    // Dashboard settings
    public static double targetTPS = -2100;
    public static boolean motorEnabled = false;

    // Nectar feedforward values
    public static double kS = 0.1178;
    public static double kV = 0.00037;

    // PID coefficients
    public static double kP = 0.0;
    public static double kI = 0.0;
    public static double kD = 0.0;

    // Maximum motor power
    public static double maxPower = 1.0;

    private DcMotorEx motor1;

    private double integral = 0.0;
    private double previousError = 0.0;
    private long previousTime = 0;

    @Override
    public void runOpMode() {

        motor1 = hardwareMap.get(
                DcMotorEx.class,
                "nectarMotor1"
        );

        motor1.setDirection(DcMotor.Direction.FORWARD);

        motor1.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        motor1.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        motor1.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        Telemetry telemetry = new MultipleTelemetry(
                this.telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        telemetry.addLine("Nectar Feedforward + PID Test");
        telemetry.addLine("Motor disabled by default");
        telemetry.update();

        waitForStart();

        previousTime = System.nanoTime();

        while (opModeIsActive()) {

            long currentTime = System.nanoTime();

            double dt =
                    (currentTime - previousTime) / 1e9;

            previousTime = currentTime;

            if (dt <= 0 || dt > 0.5) {
                dt = 0.02;
            }

            if (motorEnabled) {

                // Read motor velocity
                double rawVelocity = motor1.getVelocity();

                // Convert to positive speed magnitude
                double measuredTPS = Math.abs(rawVelocity);

                // Convert target to positive speed magnitude
                double targetSpeed = Math.abs(targetTPS);

                // Calculate error
                double error = targetSpeed - measuredTPS;

                // Integral
                integral += error * dt;

                // Derivative
                double derivative =
                        (error - previousError) / dt;

                previousError = error;

                // Feedforward
                double feedforward =
                        kS + kV * targetSpeed;

                // PID correction
                double pidOutput =
                        kP * error
                                + kI * integral
                                + kD * derivative;

                // Calculate motor power
                double power = feedforward + pidOutput;

                // Restrict power to forward direction
                double limitedMaxPower =
                        Math.max(0.0, Math.min(1.0, maxPower));

                power = Math.max(
                        0.0,
                        Math.min(limitedMaxPower, power)
                );

                motor1.setPower(power);

                // Telemetry
                telemetry.addData("Target TPS", targetTPS);
                telemetry.addData("Raw Encoder TPS", rawVelocity);
                telemetry.addData("Measured Speed", measuredTPS);
                telemetry.addData("Error", error);

                telemetry.addData("Feedforward", feedforward);
                telemetry.addData("PID Output", pidOutput);
                telemetry.addData("Motor Power", power);

            } else {

                motor1.setPower(0);

                integral = 0;
                previousError = 0;

                telemetry.addLine("Motor disabled");
                telemetry.addData(
                        "Encoder TPS",
                        motor1.getVelocity()
                );
            }

            telemetry.addData("kS", kS);
            telemetry.addData("kV", kV);

            telemetry.addData("kP", kP);
            telemetry.addData("kI", kI);
            telemetry.addData("kD", kD);

            telemetry.update();
        }

        motor1.setPower(0);
    }
}
