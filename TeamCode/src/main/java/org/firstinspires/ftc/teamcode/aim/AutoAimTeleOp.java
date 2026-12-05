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
 * INIT:  X = blue goal, B = red goal (default blue).
 * Drive: left stick = move, right stick x = turn (field-centric).
 * Shoot: hold right trigger. Balls feed ONLY while readyToFire() is true, so four balls go out
 *        as fast as the flywheel recovers, each one fired when it is predicted to go in.
 * Left bumper: auto-aim off (turret holds, flywheel off), e.g. while intaking.
 * Back: re-zero heading if the Pinpoint has drifted (robot must face the field +x direction).
 *
 * Replace the drive and feeder sections with your team's own code if you already have it.
 */
@TeleOp(name = "Auto Aim TeleOp", group = "aim")
public class AutoAimTeleOp extends LinearOpMode {

    // >>> MEASURE: goal center (top opening) in your Pinpoint field coordinates, inches <<<
    public static double BLUE_GOAL_X = -60, BLUE_GOAL_Y = -60, GOAL_Z = 38;
    public static double RED_GOAL_X  = -60, RED_GOAL_Y  =  60;
    // >>> MEASURE: where the robot starts, same coordinates <<<
    public static double START_X = 0, START_Y = 0, START_HEADING_DEG = 0;

    private DcMotor fl, fr, bl, br;

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        AutoAim aim = new AutoAim(hardwareMap);
        aim.loc.configure();
        aim.loc.setPose(START_X, START_Y, START_HEADING_DEG);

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

        boolean red = false;
        while (opModeInInit()) {
            if (gamepad1.x) red = false;
            if (gamepad1.b) red = true;
            telemetry.addData("Alliance", red ? "RED" : "BLUE");
            telemetry.addData("Turret", "line it up on the zero mark before starting");
            telemetry.update();
        }
        if (red) aim.setGoal(RED_GOAL_X, RED_GOAL_Y, GOAL_Z);
        else     aim.setGoal(BLUE_GOAL_X, BLUE_GOAL_Y, GOAL_Z);

        long last = System.nanoTime();
        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();

            aim.setEnabled(!gamepad1.left_bumper);
            aim.update();

            if (gamepad1.back) aim.loc.setPose(aim.loc.x, aim.loc.y, 0);

            // ---- field-centric mecanum (replace with yours)
            double y = -gamepad1.left_stick_y, x = gamepad1.left_stick_x, turn = gamepad1.right_stick_x;
            double h = aim.loc.headingRad;
            double rx = x * Math.cos(-h) - y * Math.sin(-h);
            double ry = x * Math.sin(-h) + y * Math.cos(-h);
            double d = Math.max(Math.abs(ry) + Math.abs(rx) + Math.abs(turn), 1);
            fl.setPower((ry + rx + turn) / d);
            bl.setPower((ry - rx + turn) / d);
            fr.setPower((ry - rx - turn) / d);
            br.setPower((ry + rx - turn) / d);

            // ---- feeder gate: only lets balls through while the shot is predicted good
            boolean wantShoot = gamepad1.right_trigger > 0.5;
            setFeeding(wantShoot && aim.readyToFire());

            long now = System.nanoTime();
            telemetry.addData("loop", "%.1f ms", (now - last) * 1e-6);
            last = now;
            aim.addTelemetry(telemetry);
            telemetry.update();
        }
        aim.stop();
    }

    /**
     * Hook this up to your transfer gate / feeder.
     * true  = let the next ball into the flywheel, false = hold balls back.
     * Tip: a sensor at the top of the transfer lets you release exactly one ball per "true" edge,
     * which keeps a ball from slipping through while the wheel is still recovering.
     */
    private void setFeeding(boolean feed) {
        // e.g. gate.setPosition(feed ? GATE_OPEN : GATE_CLOSED);
    }
}
