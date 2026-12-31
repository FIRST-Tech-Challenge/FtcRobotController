package org.firstinspires.ftc.teamcode.Testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Encoder TPR Test")
public class EncoderTest extends OpMode {

    private DcMotorEx turretShooter;
    private int startPosition;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry());

        turretShooter = hardwareMap.get(
                DcMotorEx.class, "turretShooter");

        turretShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        turretShooter.setPower(0);

        startPosition = turretShooter.getCurrentPosition();
    }

    @Override
    public void loop() {
        int currentPosition = turretShooter.getCurrentPosition();

        if (gamepad1.a) {
            startPosition = currentPosition;
        }

        telemetry.addData("Encoder Position", currentPosition);
        telemetry.addData("Ticks Traveled",
                Math.abs(currentPosition - startPosition));

        telemetry.update();
    }
}

