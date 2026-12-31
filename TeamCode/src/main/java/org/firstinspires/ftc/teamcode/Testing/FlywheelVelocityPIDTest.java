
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
@TeleOp(name = "FlywheelVelocityPIDTest")
public class FlywheelVelocityPIDTest extends LinearOpMode {

    // Dashboard settings
    public static double targetTPS = 466.67;
    public static boolean motorEnabled = false;

    // Measured linear regression values
    public static double kS = 0.1867;
    public static double kV = 0.0004029;

    // PID correction
    public static double kP = 0.0;
    public static double kI = 0.0;
    public static double kD = 0.0;

    public static double maxPower = 1.0;

    private DcMotorEx motor1;
    private DcMotorEx motor2;

    private double integral = 0.0;
    private double previousError = 0.0;
    private long previousTime;

    @Override
    public void runOpMode() {

        motor1 = hardwareMap.get(DcMotorEx.class, "turretShooter");
        motor2 = hardwareMap.get(DcMotorEx.class, "turretShooter2");

        motor1.setDirection(DcMotor.Direction.FORWARD);
        motor2.setDirection(DcMotor.Direction.REVERSE);

        motor1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        motor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        motor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        Telemetry telemetry = new MultipleTelemetry(
                this.telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        telemetry.addLine("Flywheel Feedforward + PID Test");
        telemetry.addLine("Motors disabled by default");
        telemetry.update();

        waitForStart();

        previousTime = System.nanoTime();

        while (opModeIsActive()) {

            long currentTime = System.nanoTime();
            double dt = (currentTime - previousTime) / 1e9;
            previousTime = currentTime;

            if (dt <= 0 || dt > 0.5) {
                dt = 0.02;
            }

            if (motorEnabled) {

                double velocity1 = motor1.getVelocity();
                double velocity2 = motor2.getVelocity();

                double averageTPS = (velocity1 + velocity2) / 2.0;

                double error = targetTPS - averageTPS;

                integral += error * dt;
                double derivative = (error - previousError) / dt;
                previousError = error;

                double feedforward =
                        Math.signum(targetTPS) * kS
                                + kV * targetTPS;

                double pidOutput =
                        kP * error
                                + kI * integral
                                + kD * derivative;

                double power = feedforward + pidOutput;

                power = Math.max(
                        -maxPower,
                        Math.min(maxPower, power)
                );

                motor1.setPower(power);
                motor2.setPower(power);

                telemetry.addData("Target TPS", targetTPS);
                telemetry.addData("Motor 1 TPS", velocity1);
                telemetry.addData("Motor 2 TPS", velocity2);
                telemetry.addData("Average TPS", averageTPS);
                telemetry.addData("Error", error);
                telemetry.addData("Feedforward", feedforward);
                telemetry.addData("PID Output", pidOutput);
                telemetry.addData("Motor Power", power);

            } else {

                motor1.setPower(0);
                motor2.setPower(0);

                integral = 0;
                previousError = 0;

                telemetry.addLine("Motors disabled");
            }

            telemetry.addData("kS", kS);
            telemetry.addData("kV", kV);
            telemetry.addData("kP", kP);
            telemetry.addData("kI", kI);
            telemetry.addData("kD", kD);

            telemetry.update();
        }

        motor1.setPower(0);
        motor2.setPower(0);
    }
}
