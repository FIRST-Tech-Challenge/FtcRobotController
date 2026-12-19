package org.firstinspires.ftc.teamcode.opmodes.tests.deprecated;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.LauncherConfig;

import java.util.Locale;

// Bare-bones shooting test. Doesn't drive or look for tags.
// START: flywheel spins for SPINUP_SECONDS, then the gate opens and the
// intake + transfer push the 4 preloaded balls through for SHOOT_TIME. Then it stops by itself.
// Every value is in LauncherConfig. Change it in Dashboard, then INIT again.
//
// Every loop is also written to the robot log as a CSV row (tag SimpleShootData).
// Capture on a laptop connected to the robot Wi-Fi, started before INIT, Ctrl+C after:
//   adb connect 192.168.43.1:5555
//   adb -s 192.168.43.1:5555 logcat -T 1 -v raw -s SimpleShootData:I > simple_shoot.csv
@Autonomous(name = "Simple Shoot Test", group = "Test")
@Disabled
public class SimpleShootTest extends LinearOpMode {

    private static final String DATA_TAG = "SimpleShootData";
    private static final String HEADER = "run_id,sequence,elapsed_ms,state,target_ticks_s,actual_ticks_s,"
            + "error_ticks_s,battery_v,launcher_amps,intake_amps,transfer_amps,kp,ki,kd,kf";

    private DcMotorEx launcher, intake, transfer;
    private VoltageSensor battery;
    private long runId, startNs;
    private int sequence = 0;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        Servo feeder = hardwareMap.get(Servo.class, "feeder");
        battery = hardwareMap.voltageSensor.iterator().next();

        launcher.setDirection(DcMotor.Direction.REVERSE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        feeder.setPosition(LauncherConfig.FEEDER_REST_POS);

        telemetry.addData("PIDF", "P %.1f  I %.1f  D %.1f  F %.1f",
                LauncherConfig.KP, LauncherConfig.KI, LauncherConfig.KD, LauncherConfig.KF);
        telemetry.addData("Target", LauncherConfig.TARGET_VELOCITY);
        telemetry.update();

        waitForStart();

        runId = System.currentTimeMillis();
        startNs = System.nanoTime();
        RobotLog.ii(DATA_TAG, HEADER);

        launcher.setVelocityPIDFCoefficients(LauncherConfig.KP, LauncherConfig.KI,
                LauncherConfig.KD, LauncherConfig.KF);
        launcher.setVelocity(LauncherConfig.TARGET_VELOCITY);

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < LauncherConfig.SPINUP_SECONDS) {
            update("spinup", timer);
        }

        double velocityAtFire = launcher.getVelocity();
        feeder.setPosition(LauncherConfig.FEEDER_FEED_POS);
        intake.setPower(LauncherConfig.FEED_INTAKE_POWER);
        transfer.setPower(LauncherConfig.TRANSFER_POWER);
        telemetry.log().add("Gate opened at %.0f / %.0f", velocityAtFire, LauncherConfig.TARGET_VELOCITY);

        timer.reset();
        while (opModeIsActive() && timer.seconds() < LauncherConfig.SHOOT_TIME) {
            update("shooting", timer);
        }

        launcher.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
        feeder.setPosition(LauncherConfig.FEEDER_REST_POS);
        requestOpModeStop();
    }

    private void update(String state, ElapsedTime timer) {
        double velocity = launcher.getVelocity();
        double target = LauncherConfig.TARGET_VELOCITY;

        RobotLog.ii(DATA_TAG, String.format(Locale.US,
                "%d,%d,%.1f,%s,%.0f,%.1f,%.1f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f",
                runId, sequence++, (System.nanoTime() - startNs) / 1e6, state, target, velocity,
                target - velocity, battery.getVoltage(), launcher.getCurrent(CurrentUnit.AMPS),
                intake.getCurrent(CurrentUnit.AMPS), transfer.getCurrent(CurrentUnit.AMPS),
                LauncherConfig.KP, LauncherConfig.KI, LauncherConfig.KD, LauncherConfig.KF));

        telemetry.addData("State", state);
        telemetry.addData("Seconds", timer.seconds());
        telemetry.addData("Flywheel velocity", velocity);
        telemetry.addData("Flywheel target", target);
        telemetry.update();
    }
}
