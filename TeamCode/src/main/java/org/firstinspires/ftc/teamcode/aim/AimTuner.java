package org.firstinspires.ftc.teamcode.aim;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

/**
 * Calibration OpMode: drives each part by hand and prints the numbers the README tests ask for.
 * Nothing aims automatically here. The robot does not drive.
 *
 *   Right stick X     turret power (gentle). Soft limits still apply.
 *   Dpad up / down    hood servo position +/- 0.01 (hold left bumper for +/- 0.05)
 *   Dpad right / left flywheel target +/- 100 rpm (hold left bumper for +/- 500)
 *   B                 flywheel off
 *   Right trigger     feed: transfer on, gate open, BackTransfer to FIRE (AimConfig positions)
 *
 * Gamepad 2 (feeder calibration):
 *   Dpad up / down    gate servo position +/- 0.01 (hold left bumper for +/- 0.05)
 *   Dpad right / left BackTransfer servo position +/- 0.01 (hold left bumper for +/- 0.05)
 *   Right trigger     transfer motor on (servos stay where they are)
 * Copy the positions it prints into GATE_CLOSED / GATE_OPEN / BACK_TRANSFER_HOLD / BACK_TRANSFER_FIRE.
 * Both servos start at position 0 when you press START, and telemetry shows where they are.
 * While gamepad 1's right trigger is held, they use the AimConfig positions instead.
 *
 * The hood servo moves to position 0 on START, and dpad up / down step it from there.
 */
@TeleOp(name = "Aim Tuner", group = "aim")
public class AimTuner extends LinearOpMode {

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        PinpointLocalizer loc = new PinpointLocalizer(hardwareMap);
        loc.configure();
        loc.setPose(0, 0, 0);
        Turret turret = new Turret(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap);
        Feeder feeder = new Feeder(hardwareMap);

        double gatePos = 0.0, backPos = 0.0;   // both servos start at 0 on START
        boolean lastUp2 = false, lastDown2 = false, lastLeft2 = false, lastRight2 = false;

        double hoodPos = 0.0;                  // hood servo starts at 0 on START
        boolean hoodActive = true;
        double targetRpm = 0;
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false;
        double minRpmSinceFeed = Double.MAX_VALUE;

        telemetry.addData("Aim Tuner", "turret must be on its zero mark now");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            loc.update();

            // ---- turret by hand
            turret.setRawPower(0.3 * gamepad1.right_stick_x);

            // ---- hood servo by hand
            double hoodStep = gamepad1.left_bumper ? 0.05 : 0.01;
            if (gamepad1.dpad_up && !lastUp)     { hoodPos += hoodStep; hoodActive = true; }
            if (gamepad1.dpad_down && !lastDown) { hoodPos -= hoodStep; hoodActive = true; }
            hoodPos = ShotModel.clamp(hoodPos, 0, 1);
            if (hoodActive) shooter.setHoodServo(hoodPos);

            // ---- flywheel speed by hand
            double rpmStep = gamepad1.left_bumper ? 500 : 100;
            if (gamepad1.dpad_right && !lastRight) targetRpm += rpmStep;
            if (gamepad1.dpad_left && !lastLeft)   targetRpm -= rpmStep;
            if (gamepad1.b) targetRpm = 0;
            targetRpm = ShotModel.clamp(targetRpm, 0, AimConfig.FLYWHEEL_MAX_RPM);
            shooter.setTargetRpm(targetRpm);
            shooter.update();

            lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
            lastLeft = gamepad1.dpad_left; lastRight = gamepad1.dpad_right;

            // ---- feeding, plus the lowest rpm seen while feeding (rpm sag per ball)
            boolean feed = gamepad1.right_trigger > 0.5;
            double step2 = gamepad2.left_bumper ? 0.05 : 0.01;
            if (gamepad2.dpad_up && !lastUp2)       gatePos += step2;
            if (gamepad2.dpad_down && !lastDown2)   gatePos -= step2;
            if (gamepad2.dpad_right && !lastRight2) backPos += step2;
            if (gamepad2.dpad_left && !lastLeft2)   backPos -= step2;
            gatePos = ShotModel.clamp(gatePos, 0, 1);
            backPos = ShotModel.clamp(backPos, 0, 1);
            lastUp2 = gamepad2.dpad_up; lastDown2 = gamepad2.dpad_down;
            lastLeft2 = gamepad2.dpad_left; lastRight2 = gamepad2.dpad_right;
            double transfer2 = gamepad2.right_trigger > 0.5 ? AimConfig.TRANSFER_POWER : 0;

            if (feed) feeder.set(true, true);
            else      feeder.setRaw(transfer2, gatePos, backPos);
            double rpm = shooter.rpm();
            if (feed) minRpmSinceFeed = Math.min(minRpmSinceFeed, rpm);
            if (gamepad1.a) minRpmSinceFeed = Double.MAX_VALUE;   // A resets the sag reading

            // ---- telemetry
            telemetry.addData("Gate position (gamepad2 dpad up/down)", "%.2f%s", gatePos,
                    feed ? String.format("  [feeding: using GATE_OPEN %.2f]", AimConfig.GATE_OPEN) : "");
            telemetry.addData("BackTransfer position (gamepad2 dpad left/right)", "%.2f%s", backPos,
                    feed ? String.format("  [feeding: using BACK_TRANSFER_FIRE %.2f]",
                            AimConfig.BACK_TRANSFER_FIRE) : "");
            telemetry.addData("Turret angle", "%.1f°  (%d ticks, %.2f ticks/°)",
                    turret.angleDeg(), turret.ticks(), Turret.ticksPerDeg());
            telemetry.addData("Turret speed", "%.0f °/s", turret.velocityDps());
            telemetry.addData("Hood servo", hoodActive ? String.format("%.2f", hoodPos) : "not moved yet");
            telemetry.addData("Hood angle the code would assume", hoodActive ? String.format("%.1f°",
                    AimConfig.HOOD_ANGLE_A_DEG + (hoodPos - AimConfig.HOOD_SERVO_A)
                            / (AimConfig.HOOD_SERVO_B - AimConfig.HOOD_SERVO_A)
                            * (AimConfig.HOOD_ANGLE_B_DEG - AimConfig.HOOD_ANGLE_A_DEG)) : "-");
            telemetry.addData("Flywheel target / measured", "%.0f / %.0f rpm", targetRpm, rpm);
            telemetry.addData("Flywheel motor", shooter.diagnostics());
            telemetry.addData("Predicted exit speed", "%.0f in/s (efficiency %.2f)",
                    ShotModel.exitSpeedFromRpm(rpm, 100), AimConfig.EXIT_SPEED_EFFICIENCY);
            telemetry.addData("Lowest rpm while feeding (A resets)",
                    minRpmSinceFeed == Double.MAX_VALUE ? "-" : String.format("%.0f", minRpmSinceFeed));
            telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f°", loc.x, loc.y, Math.toDegrees(loc.headingRad));
            telemetry.addData("Velocity", "vx %.1f  vy %.1f in/s  turn %.0f °/s",
                    loc.vx, loc.vy, Math.toDegrees(loc.omega));
            telemetry.update();
        }
        turret.stop();
        shooter.stop();
        feeder.stop();
    }
}
