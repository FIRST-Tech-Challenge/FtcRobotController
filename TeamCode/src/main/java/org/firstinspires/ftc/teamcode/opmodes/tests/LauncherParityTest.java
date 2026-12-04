package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.LauncherConfig;

// Bare-bones shooting test. Spin up, open the gate, shoot the 4 preloaded balls.
// PIDF and velocity come from LauncherConfig, the same values StandaloneBlueScoringAuto uses.
@Autonomous(name = "Launcher Parity Test", group = "Test")
public class LauncherParityTest extends LinearOpMode {

    private DcMotorEx launcher;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        DcMotor transfer = hardwareMap.get(DcMotor.class, "transfer");
        Servo feeder = hardwareMap.get(Servo.class, "feeder");

        launcher.setDirection(DcMotor.Direction.REVERSE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        feeder.setPosition(LauncherConfig.FEEDER_REST_POS);

        waitForStart();

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < LauncherConfig.READY_TIMEOUT
                && Math.abs(launcher.getVelocity() - LauncherConfig.TARGET_VELOCITY) > LauncherConfig.VELOCITY_TOLERANCE) {
            tick("spinning up");
        }

        feeder.setPosition(LauncherConfig.FEEDER_FEED_POS);
        intake.setPower(LauncherConfig.FEED_INTAKE_POWER);
        transfer.setPower(LauncherConfig.TRANSFER_POWER);
        timer.reset();
        while (opModeIsActive() && timer.seconds() < LauncherConfig.SHOOT_TIME) {
            tick("shooting");
        }

        launcher.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
        feeder.setPosition(LauncherConfig.FEEDER_REST_POS);
    }

    private void tick(String state) {
        launcher.setVelocityPIDFCoefficients(LauncherConfig.KP, LauncherConfig.KI,
                LauncherConfig.KD, LauncherConfig.KF);
        launcher.setVelocity(LauncherConfig.TARGET_VELOCITY);

        telemetry.addData("State", state);
        telemetry.addData("Flywheel velocity", launcher.getVelocity());
        telemetry.addData("Flywheel target", LauncherConfig.TARGET_VELOCITY);
        telemetry.update();
    }
}
