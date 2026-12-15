package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.control.ShooterFeedController;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Team 33541 shooter system identification: runs fixed tests on the shooter and supply and
 * records everything to a CSV file on the Control Hub. tools/shooter-sim/SysIdFit then fits
 * the simulator to these logs, so ShooterSim tunes the PIDF against the real robot.
 * Steps are in tools/shooter-sim/README.md.
 *
 * Tests:
 *   SHOOTER STEP - shooter only, fixed powers 1.0, coast, 0.25, 0.5, 0.75, 1.0, coast (21 s).
 *                  Measures flywheel inertia, friction and motor strength.
 *   SUPPLY STEP  - supply only, fixed powers (11 s). TAKE THE BALLS OUT FIRST.
 *                  Measures the supply the same way.
 *   BURST        - the real Shooter Bot controller: spins up, waits until steady, feeds for
 *                  3 s, then coasts. LOAD THE BALLS FIRST. Measures what a ball does to the
 *                  flywheel.
 *
 * Controls (gamepad1):
 *   Dpad left/right  - choose test
 *   Dpad up/down     - burst target RPM +/- 250
 *   X                - number of balls loaded for the burst (1-4)
 *   Y                - ball blocker toggle (set it the way you shoot before a burst)
 *   Right bumper     - START the selected test
 *   A or B           - STOP the test now (the log is still saved, marked aborted)
 *
 * Logs: /sdcard/FIRST/sysid/33541_<test>_<date>.csv on the Control Hub.
 * Motor directions and modes must match ShooterBot33541.
 */
@TeleOp(name = "33541: Shooter SysId", group = "33541")
public class ShooterSysId33541 extends LinearOpMode {

    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double SUPPLY_TICKS_PER_REV = 145.1;
    private static final double BLOCKER_START = 0.0;
    private static final double BLOCKER_OTHER = 0.4;

    private static final String[] TEST_NAMES = {"shooter_step", "supply_step", "burst"};
    private static final String[] TEST_LABELS = {
            "SHOOTER STEP (shooter only, 21 s)",
            "SUPPLY STEP (TAKE BALLS OUT, 11 s)",
            "BURST (LOAD BALLS, about 10 s)"};

    /** {power, seconds} phases. */
    private static final double[][] SHOOTER_STEPS = {
            {1.0, 2.5}, {0.0, 5.0}, {0.25, 2.0}, {0.5, 2.0}, {0.75, 2.0}, {1.0, 2.0}, {0.0, 5.0}};
    private static final double[][] SUPPLY_STEPS = {
            {1.0, 1.5}, {0.0, 1.5}, {0.3, 1.5}, {0.6, 1.5}, {1.0, 1.5}, {0.4, 1.5}, {0.0, 1.5}};

    // Burst phases
    private static final double BURST_READY_HOLD = 1.0;   // s steady at target before feeding
    private static final double BURST_SPINUP_TIMEOUT = 6.0;
    private static final double BURST_FEED_TIME = 3.0;
    private static final double BURST_AFTER_TIME = 1.0;
    private static final double BURST_COAST_TIME = 3.0;

    private DcMotorEx shooter, intake, supply;
    private VoltageSensor battery;
    private String lastResult = "none yet";

    @Override
    public void runOpMode() {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        supply = hardwareMap.get(DcMotorEx.class, "supply");
        Servo blocker = hardwareMap.get(Servo.class, "ballin");
        battery = hardwareMap.voltageSensor.iterator().next();
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Same as ShooterBot33541.
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        supply.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        supply.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        for (DcMotorEx m : new DcMotorEx[]{shooter, intake, supply}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        blocker.setDirection(Servo.Direction.REVERSE);

        int test = 0;
        double target = 3000;
        int balls = 4;
        boolean blockerAtStart = true;
        boolean lastLeft = false, lastRight = false, lastUp = false, lastDown = false,
                lastX = false, lastY = false, lastRb = false;

        telemetry.addLine("33541 Shooter SysId ready - press START");
        telemetry.update();
        waitForStart();
        blocker.setPosition(BLOCKER_START);

        while (opModeIsActive()) {
            if (gamepad1.dpad_right && !lastRight) test = (test + 1) % TEST_NAMES.length;
            if (gamepad1.dpad_left && !lastLeft) test = (test + TEST_NAMES.length - 1) % TEST_NAMES.length;
            if (gamepad1.dpad_up && !lastUp) target = Range.clip(target + 250, 500, 6000);
            if (gamepad1.dpad_down && !lastDown) target = Range.clip(target - 250, 500, 6000);
            if (gamepad1.x && !lastX) balls = balls % 4 + 1;
            if (gamepad1.y && !lastY) {
                blockerAtStart = !blockerAtStart;
                blocker.setPosition(blockerAtStart ? BLOCKER_START : BLOCKER_OTHER);
            }
            boolean start = gamepad1.right_bumper && !lastRb;
            lastRight = gamepad1.dpad_right;
            lastLeft = gamepad1.dpad_left;
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastX = gamepad1.x;
            lastY = gamepad1.y;
            lastRb = gamepad1.right_bumper;

            if (start) {
                lastResult = runTest(test, target, balls,
                        blockerAtStart ? BLOCKER_START : BLOCKER_OTHER);
                continue;
            }

            telemetry.addData("Test (dpad L/R)", TEST_LABELS[test]);
            telemetry.addData("Burst target (dpad U/D)", "%.0f RPM", target);
            telemetry.addData("Balls loaded (X)", balls);
            telemetry.addData("Ball blocker (Y)", "%.2f", blockerAtStart ? BLOCKER_START : BLOCKER_OTHER);
            telemetry.addLine();
            telemetry.addLine("Right bumper = START test.   A or B = STOP.");
            telemetry.addData("Last log", lastResult);
            telemetry.update();
        }
        stopMotors();
    }

    /** Runs one test, saves the log and returns a line describing the result. */
    private String runTest(int test, double target, int balls, double blockerPos) {
        boolean burst = TEST_NAMES[test].equals("burst");
        double[][] steps = test == 0 ? SHOOTER_STEPS : SUPPLY_STEPS;
        double total = 0;
        for (double[] s : steps) total += s[1];

        ShooterFeedController ctrl = new ShooterFeedController(ShooterFeedController.Gains.tuned());
        StringBuilder csv = new StringBuilder(1 << 20);
        csv.append("t,phase,shooterPower,supplyPower,intakePower,feed,shooterPos,shooterVel,")
           .append("supplyPos,supplyVel,voltage,shooterAmps,supplyAmps\n");

        long t0 = System.nanoTime();
        double lastT = 0, voltage = battery.getVoltage();
        double readySince = -1, feedStart = -1, feedEnd = -1, coastStart = -1;
        boolean aborted = false;
        int rows = 0;

        while (opModeIsActive()) {
            if (gamepad1.a || gamepad1.b) {
                aborted = true;
                break;
            }
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.clearBulkCache();
            double t = (System.nanoTime() - t0) * 1e-9;
            double dt = t - lastT;
            lastT = t;
            double rawVolts = battery.getVoltage();
            voltage = 0.9 * voltage + 0.1 * rawVolts;
            int shooterPos = shooter.getCurrentPosition();
            double shooterVel = shooter.getVelocity();
            int supplyPos = supply.getCurrentPosition();
            double supplyVel = supply.getVelocity();

            double sP = 0, pP = 0, iP = 0;
            int feed = 0;
            String phase;
            boolean done = false;

            if (!burst) {
                double acc = 0, power = 0;
                int index = -1;
                for (int i = 0; i < steps.length; i++) {
                    if (t < acc + steps[i][1]) { power = steps[i][0]; index = i; break; }
                    acc += steps[i][1];
                }
                if (index < 0) done = true;
                phase = "step" + index;
                if (test == 0) sP = power; else pP = power;
            } else {
                double rpm = shooterVel * 60.0 / SHOOTER_TICKS_PER_REV;
                double supplyRpm = supplyVel * 60.0 / SUPPLY_TICKS_PER_REV;
                boolean shooterOn = coastStart < 0;
                if (feedStart < 0) {
                    phase = "spinup";
                    boolean near = Math.abs(rpm - target) <= 0.02 * target;
                    readySince = near ? (readySince < 0 ? t : readySince) : -1;
                    if ((readySince >= 0 && t - readySince >= BURST_READY_HOLD) || t > BURST_SPINUP_TIMEOUT) {
                        feedStart = t;
                    }
                } else if (t - feedStart < BURST_FEED_TIME) {
                    phase = "feed";
                    feed = 1;
                } else if (feedEnd < 0 || t - feedEnd < BURST_AFTER_TIME) {
                    if (feedEnd < 0) feedEnd = t;
                    phase = "after";
                } else {
                    if (coastStart < 0) coastStart = t;
                    shooterOn = false;
                    phase = "coast";
                    if (t - coastStart > BURST_COAST_TIME) done = true;
                }
                ctrl.update(dt > 0 ? dt : 0.01, shooterOn, target, feed == 1, false, rpm, supplyRpm, voltage);
                sP = ctrl.shooterPower;
                pP = ctrl.supplyPower;
                iP = ctrl.intakePower;
            }
            if (done) break;

            shooter.setPower(sP);
            supply.setPower(pP);
            intake.setPower(iP);

            // Currents are not in the bulk read and slow the loop, so only the step tests read them.
            String sAmps = "", pAmps = "";
            if (!burst) {
                sAmps = String.format(Locale.US, "%.3f", shooter.getCurrent(CurrentUnit.AMPS));
                pAmps = String.format(Locale.US, "%.3f", supply.getCurrent(CurrentUnit.AMPS));
            }
            csv.append(String.format(Locale.US, "%.4f,%s,%.4f,%.4f,%.4f,%d,%d,%.1f,%d,%.1f,%.3f,%s,%s\n",
                    t, phase, sP, pP, iP, feed, shooterPos, shooterVel, supplyPos, supplyVel,
                    rawVolts, sAmps, pAmps));
            rows++;

            telemetry.addData("Running", TEST_LABELS[test]);
            telemetry.addData("Phase", "%s  %.1f s%s", phase, t, burst ? "" : String.format(Locale.US, " / %.1f s", total));
            telemetry.addData("Shooter", "%.0f RPM  power %.2f", shooterVel * 60.0 / SHOOTER_TICKS_PER_REV, sP);
            telemetry.addData("Supply", "%.0f RPM  power %.2f", supplyVel * 60.0 / SUPPLY_TICKS_PER_REV, pP);
            telemetry.addLine("A or B = STOP");
            telemetry.update();
        }
        stopMotors();

        String meta = String.format(Locale.US,
                "# test=%s target=%.0f balls=%d blocker=%.2f aborted=%d rows=%d shooterTicksPerRev=%.1f supplyTicksPerRev=%.1f\n",
                TEST_NAMES[test], burst ? target : 0, burst ? balls : 0, blockerPos, aborted ? 1 : 0, rows,
                SHOOTER_TICKS_PER_REV, SUPPLY_TICKS_PER_REV);
        String name = "33541_" + TEST_NAMES[test] + "_"
                + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date())
                + (aborted ? "_aborted" : "") + ".csv";
        File dir = new File(AppUtil.FIRST_FOLDER, "sysid");
        File file = new File(dir, name);
        try {
            if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("can't create " + dir);
            OutputStream out = new FileOutputStream(file);
            try {
                out.write(meta.getBytes("UTF-8"));
                out.write(csv.toString().getBytes("UTF-8"));
            } finally {
                out.close();
            }
            return (aborted ? "ABORTED, saved " : "saved ") + name + " (" + rows + " rows)";
        } catch (IOException e) {
            return "SAVE FAILED: " + e.getMessage();
        }
    }

    private void stopMotors() {
        shooter.setPower(0);
        supply.setPower(0);
        intake.setPower(0);
    }
}
