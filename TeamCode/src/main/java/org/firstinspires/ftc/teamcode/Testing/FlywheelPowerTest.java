
package org.firstinspires.ftc.teamcode.Testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@Config
@TeleOp(name = "Flywheel Power vs TPS")
public class FlywheelPowerTest extends LinearOpMode {

    // Change this from FTC Dashboard
    public static double motorPower = 0.0;

    private static final double TICKS_PER_REV = 28.0;

    private DcMotorEx flywheel1;
    private DcMotorEx flywheel2;

    @Override
    public void runOpMode() {

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        flywheel1 = hardwareMap.get(
                DcMotorEx.class, "turretShooter"
        );

        flywheel2 = hardwareMap.get(
                DcMotorEx.class, "turretShooter2"
        );

        flywheel1.setDirection(DcMotor.Direction.FORWARD);
        flywheel2.setDirection(DcMotor.Direction.REVERSE);

        flywheel1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        flywheel1.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        flywheel2.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        telemetry.addLine("Ready - change motorPower in Dashboard");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {

                // Keep power within the safe range
                double power = Math.max(
                        0.0, Math.min(1.0, motorPower)
                );

                // Apply the same power to both motors
                flywheel1.setPower(power);
                flywheel2.setPower(power);

                // Read encoder velocity (ticks per second)
                double tps1 = Math.abs(flywheel1.getVelocity());
                double tps2 = Math.abs(flywheel2.getVelocity());

                double averageTPS = (tps1 + tps2) / 2.0;

                // Battery voltage
                double voltage = getBatteryVoltage();

                telemetry.addLine("===== POWER TEST =====");

                telemetry.addData("Power", "%.2f", power);

                telemetry.addLine("===== MOTOR SPEED =====");

                telemetry.addData("Motor 1 TPS", "%.2f", tps1);
                telemetry.addData("Motor 2 TPS", "%.2f", tps2);
                telemetry.addData("Average TPS", "%.2f", averageTPS);

                telemetry.addData(
                        "Average RPM",
                        "%.1f",
                        averageTPS * 60.0 / TICKS_PER_REV
                );

                telemetry.addLine("===== BATTERY =====");
                telemetry.addData("Voltage", "%.2f V", voltage);

                telemetry.update();

                sleep(50);
            }

        } finally {
            motorPower = 0.0;
            flywheel1.setPower(0);
            flywheel2.setPower(0);
        }
    }

    private double getBatteryVoltage() {

        double result = Double.POSITIVE_INFINITY;

        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double voltage = sensor.getVoltage();

            if (voltage > 0) {
                result = Math.min(result, voltage);
            }
        }

        return result == Double.POSITIVE_INFINITY ? 0.0 : result;
    }
}
