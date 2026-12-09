package org.firstinspires.ftc.teamcode.aim;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.List;

/**
 * Test TeleOp for shoot-on-the-move.
 *
 * INIT:  B = red goal (default), X = blue goal.
 * Drive: left stick = move, right stick x = turn (robot-centric: "forward" is the robot's front).
 * Right trigger: transfer intakes (runs forward, power follows the trigger). While it is pressed
 *        past halfway, the gate opens ONLY while readyToFire() is true, so balls go out as fast
 *        as the flywheel recovers, each one fired when it is predicted to go in.
 * Left trigger: transfer runs in reverse (gate stays closed).
 * Left bumper: auto-aim off (turret holds, flywheel off), e.g. while intaking.
 * Back: re-zero heading if the Pinpoint has drifted (robot must face the field +x direction).
 *
 * Calibration (see AimCalibration): stand still at a spot and shoot.
 *   Dpad up / down     flywheel speed +/- 1 %   (short -> up, long -> down)
 *   Dpad left / right  turret aim left / right 0.5 deg
 *   Right bumper       hold with the right trigger to fire even when not READY (testing only)
 *   Y                  SAVE this spot: the trims become part of the auto aim at this distance,
 *                      written to /sdcard/FIRST/aim_calibration.csv and loaded every run
 *   A                  reset the live trims to 0 (nothing saved)
 *   X                  delete the saved point nearest this distance
 *
 * Replace the drive and feeder sections with your team's own code if you already have it.
 */
@TeleOp(name = "Auto Aim TeleOp", group = "aim")
public class AutoAimTeleOp extends LinearOpMode {

    // Goal center (top opening) in Pinpoint field coordinates, inches. GOAL_Z = height of the
    // opening's CENTER above the floor (same for both goals).
    public static double RED_GOAL_X  = 58, RED_GOAL_Y  = 58;
    public static double GOAL_Z = 66 + 7.0 * Math.sin(Math.toRadians(60));  // bottom edge at 66 in + half the 14 in opening at 60 deg = 72.06 in
    // >>> MEASURE: the blue goal has not been measured. Until it is, BLUE uses the red goal. <<<
    public static boolean BLUE_GOAL_MEASURED = false;
    public static double BLUE_GOAL_X = RED_GOAL_X, BLUE_GOAL_Y = RED_GOAL_Y;
    // Where the robot starts, same coordinates. Heading 0 = robot facing the field +x direction.
    // (7.0875, 8.75) = robot in the corner with its 17.5 in length along y, so it faces +y (90 deg).
    public static double START_X = 7.0875, START_Y = 8.75, START_HEADING_DEG = 90;

    private DcMotor fl, fr, bl, br;
    private Feeder feeder;

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        AutoAim aim = new AutoAim(hardwareMap);
        aim.loc.configure();
        aim.loc.setPose(START_X, START_Y, START_HEADING_DEG);
        feeder = new Feeder(hardwareMap);

        // ---- drive (replace with yours)
        // Names and directions match Constants.drivetrainConfig (pedro/Constants.java).
        fl = hardwareMap.get(DcMotor.class, "LF");
        fr = hardwareMap.get(DcMotor.class, "RF");
        bl = hardwareMap.get(DcMotor.class, "LB");
        br = hardwareMap.get(DcMotor.class, "RB");
        fl.setDirection(DcMotorSimple.Direction.FORWARD);
        fr.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{fl, fr, bl, br})
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        String calMsg = AimCalibration.load();
        ShotModel.speedTrim = 1.0;

        boolean red = true;
        while (opModeInInit()) {
            telemetry.addData("Calibration", calMsg);
            if (gamepad1.x) red = false;
            if (gamepad1.b) red = true;
            telemetry.addData("Alliance", red ? "RED  (X = blue)" : "BLUE  (B = red)");
            if (!red && !BLUE_GOAL_MEASURED)
                telemetry.addData("WARNING", "blue goal not measured yet: aiming at the RED goal");
            telemetry.addData("Turret", "line it up on the zero mark before starting");
            telemetry.update();
        }
        if (red) aim.setGoal(RED_GOAL_X, RED_GOAL_Y, GOAL_Z);
        else     aim.setGoal(BLUE_GOAL_X, BLUE_GOAL_Y, GOAL_Z);

        long last = System.nanoTime();
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false;
        boolean lastY = false, lastA = false, lastX = false;
        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();

            // ---- calibration trims (edge-triggered, one step per press)
            if (gamepad1.dpad_up && !lastUp)       ShotModel.speedTrim += AimConfig.TRIM_SPEED_STEP;
            if (gamepad1.dpad_down && !lastDown)   ShotModel.speedTrim -= AimConfig.TRIM_SPEED_STEP;
            if (gamepad1.dpad_left && !lastLeft)   aim.turretTrimDeg += AimConfig.TRIM_TURRET_STEP_DEG;
            if (gamepad1.dpad_right && !lastRight) aim.turretTrimDeg -= AimConfig.TRIM_TURRET_STEP_DEG;
            ShotModel.speedTrim = ShotModel.clamp(ShotModel.speedTrim, 0.7, 1.3);
            if (gamepad1.a && !lastA) { ShotModel.speedTrim = 1.0; aim.turretTrimDeg = 0; calMsg = "trims reset"; }
            if (gamepad1.y && !lastY) calMsg = aim.saveCalibrationPoint();
            if (gamepad1.x && !lastX) calMsg = aim.deleteCalibrationPoint();
            lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
            lastLeft = gamepad1.dpad_left; lastRight = gamepad1.dpad_right;
            lastY = gamepad1.y; lastA = gamepad1.a; lastX = gamepad1.x;

            aim.setEnabled(!gamepad1.left_bumper);
            aim.update();

            if (gamepad1.back) aim.loc.setPose(aim.loc.x, aim.loc.y, 0);

            // ---- robot-centric mecanum (same math as "2827 Test Robot"). It does not use the
            //      Pinpoint heading, so the sticks drive the robot even if odometry is wrong.
            double axial = -gamepad1.left_stick_y, lateral = gamepad1.left_stick_x, yaw = gamepad1.right_stick_x;
            double flP = axial + lateral + yaw;
            double frP = axial - lateral - yaw;
            double blP = axial - lateral + yaw;
            double brP = axial + lateral - yaw;
            double max = Math.max(1.0, Math.max(Math.max(Math.abs(flP), Math.abs(frP)),
                                                Math.max(Math.abs(blP), Math.abs(brP))));
            fl.setPower(flP / max);
            fr.setPower(frP / max);
            bl.setPower(blP / max);
            br.setPower(brP / max);

            // ---- transfer: right trigger intakes (forward), left trigger reverses.
            //      The gate opens only while the right trigger is held past halfway AND the shot
            //      is predicted good.
            double transferPower = AimConfig.TRANSFER_POWER
                    * (gamepad1.right_trigger - gamepad1.left_trigger);
            boolean wantShoot = gamepad1.right_trigger > 0.5 && gamepad1.left_trigger < 0.1;
            // Outside the scoring zone the gate stays CLOSED and BackTransfer stays on HOLD.
            // Right bumper overrides READY / the zone for calibration test shots.
            boolean forceFire = gamepad1.right_bumper && !gamepad1.left_bumper;
            feeder.set(transferPower, wantShoot && (forceFire || (aim.inZone() && aim.readyToFire())));

            long now = System.nanoTime();
            telemetry.addData("CALIBRATE", "dist %.0f in | speed trim %+.0f%% | turret trim %+.1f° (total %+.1f°)",
                    aim.calibrationDistance(), (ShotModel.speedTrim - 1) * 100,
                    aim.turretTrimDeg, aim.turretOffsetDeg());
            telemetry.addData("  keys", "dpad up/dn speed, left/rt turret, Y save, A reset, X delete, RB force fire");
            telemetry.addData("  last", calMsg);
            telemetry.addData("  SPEED_BIAS_TABLE", AimCalibration.asJava(AimConfig.SPEED_BIAS_TABLE));
            telemetry.addData("  TURRET_TRIM_TABLE", AimCalibration.asJava(AimConfig.TURRET_TRIM_TABLE));
            telemetry.addData("Alliance", red ? "RED" : (BLUE_GOAL_MEASURED ? "BLUE" : "BLUE (using red goal)"));
            telemetry.addData("gamepad1 sticks LX / LY / RX", "%.2f / %.2f / %.2f",
                    gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);
            telemetry.addData("drive power fl/fr/bl/br", "%.2f / %.2f / %.2f / %.2f",
                    flP / max, frP / max, blP / max, brP / max);
            telemetry.addData("transfer power", "%.2f", transferPower);
            telemetry.addData("loop", "%.1f ms", (now - last) * 1e-6);
            last = now;
            aim.addTelemetry(telemetry);
            telemetry.update();
        }
        aim.stop();
        feeder.stop();
    }
}
