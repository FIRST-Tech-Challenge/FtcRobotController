package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Mechanisms.Intake;
import org.firstinspires.ftc.teamcode.Mechanisms.IntakeIORev;
import org.firstinspires.ftc.teamcode.Mechanisms.MecanumDrive;
import org.firstinspires.ftc.teamcode.Mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.Mechanisms.ShooterIORev;

@TeleOp(name = "Mecanum Drive", group = "TeleOp")
public class MainTeleOp extends OpMode {
    MecanumDrive drive = new MecanumDrive();
    Intake intake;
    Shooter shooter;
    double forward, strafe, rotate;

    // Raise if joysticks drift on their own; lower if small stick pushes feel sluggish.
    private static final double DEADBAND = 0.05;   // ~5% stick = dead zone

    // Speed multiplier (0.0 to 1.0) for the four drive wheels while holding right bumper.
    private static final double SLOW_MODE_SCALE = 0.4; // 40% speed in precision

    // How far you must pull the left or right trigger (0.0 to 1.0) to activate eject or feed.
    private static final double TRIGGER_THRESHOLD = 0.1;

    // Set to true to start in Field-Centric drive, or false to start in Robot-Centric drive.
    private boolean fieldCentric = false;
    private boolean lastDpadUp = false;

    @Override
    public void init() {
        drive.init(hardwareMap);
        intake = new Intake(new IntakeIORev(hardwareMap));
        shooter = new Shooter(new ShooterIORev(hardwareMap));

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        //  grabs all encoder velocities, analog inputs, and digital pins in a single ~3 ms
        //  packet instead of 4 separate ~3 ms packets. This reduces the time spent waiting for
        //  hardware reads and allows the loop() to run faster.
        for (LynxModule lynxModule : hardwareMap.getAll(LynxModule.class)) {
            lynxModule.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    @Override
    public void loop() {

        //It is also done here so it does it every time the loop is ran not only when init is pressed
        for (LynxModule lynxModule : hardwareMap.getAll(LynxModule.class)) {
            lynxModule.clearBulkCache();
        }

        // Read raw joystick inputs
        forward = -gamepad1.left_stick_y;
        strafe = gamepad1.left_stick_x;
        rotate = gamepad1.right_stick_x;

        // Apply joystick deadbands to eliminate stick drift
        forward = applyDeadband(forward, DEADBAND);
        strafe = applyDeadband(strafe, DEADBAND);
        rotate = applyDeadband(rotate, DEADBAND);

        // Precision / Slow Mode
        if (gamepad1.y) {
            forward *= SLOW_MODE_SCALE;
            strafe *= SLOW_MODE_SCALE;
        }

        if (gamepad1.dpad_down) {
            drive.resetYaw();
        }
        // toggles once per press between Field-Centric and Robot-Centric driving.
        boolean dpadUp = gamepad1.dpad_up;
        if (dpadUp && !lastDpadUp) {
            fieldCentric = !fieldCentric;
            if (fieldCentric) {
                drive.resetYaw();
            }
        }
        lastDpadUp = dpadUp;

        if (fieldCentric) {
            drive.driveFieldRelativeWithHeadingHold(forward, strafe, rotate);
        } else {
            drive.driveRobotCentricWithHeadingHold(forward, strafe, rotate);
        }


        //drive.driveRobotCentricWithHeadingHold(forward, strafe, rotate);
        //drive.driveFieldRelative(forward, strafe, rotate);

        boolean intakeOnlyBtn = gamepad1.left_trigger > TRIGGER_THRESHOLD;
        boolean bothBtn = gamepad1.right_trigger > TRIGGER_THRESHOLD;
        boolean ejectBtn = gamepad1.right_bumper;
        boolean readyToShoot = shooter.isAtSpeed(75.0);
        intake.update(intakeOnlyBtn, bothBtn, ejectBtn, readyToShoot);
        // X = lower RPM flywheel preset, B = higher RPM preset, A = stop flywheel.
        shooter.runShooter(gamepad1.x, gamepad1.b, gamepad1.a);

        // Add target and actual RPM to your telemetry screen to check performance live:
        telemetry.addData("Target RPM", "%.0f", shooter.getTargetRPM());
        telemetry.addData("Actual RPM", "%.0f", shooter.getCurrentRPM());
        telemetry.addData("Target Heading (deg)", drive.getTargetHeadingDegrees());
        telemetry.addData("Heading Error (deg)", drive.getHeadingErrorDegrees());
        telemetry.addData("Yaw (deg)",        "%.1f", drive.getYawDegrees());
        telemetry.addData("Fwd / Strf / Rot", "%.2f / %.2f / %.2f", forward, strafe, rotate);
        telemetry.addData("Battery Voltage",   "%.1fV", shooter.getBatteryVoltage());
        telemetry.addData("Slow Mode",        gamepad1.y ? "ON" : "off");
        telemetry.update();

    }
    private double applyDeadband(double value, double threshold) {
        if (Math.abs(value) < threshold) {
            return 0.0;
        }
        double scaled = (Math.abs(value) - threshold) / (1.0 - threshold);
        // squaring the scaled input creates a true exponential response curve
        return Math.pow(scaled, 2) * Math.signum(value);
    }
}

