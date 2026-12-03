package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

// Shoots like MainTeleOpBase, but as an auto. Same hardware setup, PIDF call, FLOAT zero power,
// velocity and feeder positions. The flywheel starts at the beginning and is never stopped, like teleop.
@Config
@Autonomous(name = "Launcher Parity Test", group = "Test")
public class LauncherParityTest extends LinearOpMode {

    // copied from MainTeleOpBase
    public static double KP = 28, KI = 1, KD = 0, KF = 13;
    public static double VELOCITY = 1920;
    public static double FEED_OPEN = 0.04, FEED_CLOSED = 0.3;
    public static double INTAKE_POWER = 0.35;

    public static double VEL_TOLERANCE = 50;
    public static double READY_TIMEOUT = 3.0;   // seconds to wait for the flywheel
    public static double SHOOT_TIME = 4.0;      // seconds the gate stays open, long enough for 4 balls

    private DcMotorEx launcher;
    private DcMotor intake;
    private Servo feeder;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        intake = hardwareMap.get(DcMotor.class, "intake");
        feeder = hardwareMap.get(Servo.class, "feeder");

        launcher.setDirection(DcMotor.Direction.REVERSE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        feeder.setPosition(FEED_CLOSED);

        telemetry.addData("Status", "Ready");
        telemetry.update();

        waitForStart();

        // wait for the flywheel to reach speed
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && !ready() && timer.seconds() < READY_TIMEOUT) {
            tick("spinning up");
        }

        // shoot the 4 preloaded balls: retract the gate (FEED_OPEN, same as holding left trigger in
        // teleop) and run the intake to push them into the flywheel
        feeder.setPosition(FEED_OPEN);
        intake.setPower(INTAKE_POWER);
        timer.reset();
        while (opModeIsActive() && timer.seconds() < SHOOT_TIME) {
            tick("shooting");
        }

        feeder.setPosition(FEED_CLOSED);
        intake.setPower(0);

        // keep the flywheel running so the numbers stay on screen
        while (opModeIsActive()) {
            tick("done");
        }
        launcher.setPower(0);
    }

    private boolean ready() {
        return Math.abs(launcher.getVelocity() - VELOCITY) < VEL_TOLERANCE;
    }

    // same as the teleop loop: PIDF and velocity are set every pass
    private void tick(String state) {
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(KP, KI, KD, KF));
        launcher.setVelocity(VELOCITY);

        telemetry.addData("State", state);
        telemetry.addData("velocity", launcher.getVelocity());
        telemetry.addData("target", VELOCITY);
        telemetry.update();
    }
}
