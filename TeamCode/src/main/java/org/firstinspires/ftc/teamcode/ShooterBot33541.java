package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.control.ShooterFeedController;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;

/**
 * Team 33541 shooter bot TeleOp.
 *
 * Hardware (names must match the active robot configuration):
 *   LF, LB, RF, RB    - mecanum chassis motors (see MecanumDrive)
 *   "shooter"         - goBILDA 5203 1:1 flywheel motor, PIDF on RPM
 *   "intake"          - goBILDA 5203, spins opposite to "supply"
 *   "supply"          - goBILDA 5203 5.2:1, PIDF on RPM (its ENCODER CABLE must be plugged in)
 *   "ballin"          - ball blocker servo that holds the 4 balls back; travels 0.0 to 0.4
 *   "flower1"         - left flower servo (pollen); goes to 0 at START, moves to 0.58
 *   "flower2"         - right flower servo, mirrored to flower1; goes to 1 at START, moves to 0.42
 *
 * Shooter and supply work together (control/ShooterFeedController): while shooting, the
 * supply only feeds as fast as the flywheel can recover, so holding RT gives evenly spaced,
 * equally fast shots. The gains were tuned in the simulator (tools/shooter-sim).
 *
 * Controls (gamepad1):
 *   Left stick       - drive forward/back (Y) and strafe left/right (X)
 *   Right stick X    - turn
 *   Right trigger    - hold: feed (intake + supply). Shooter on: paced to the flywheel.
 *                      Shooter off: collect at full speed.
 *   Left trigger     - hold: reverse intake + supply at full power (clear a jam)
 *   B                - shooter on/off
 *   Dpad up/down     - shooter target speed +/- 250 RPM
 *   Y                - ball blocker: toggle between 0.0 and 0.4
 *   X                - flowers: toggle between start and 0.58 of travel
 *   A                - EMERGENCY STOP: hold to stop every motor; release to carry on
 *
 * Live tuning (gamepad2; values reset when the OpMode restarts, so copy good ones below):
 *   Dpad left/right  - pick: shooter P, I, D, F, supply P, I, F, feed RPM
 *   Dpad up/down     - selected value x1.25 / /1.25 (up from 0 restores its default)
 *   X                - set the selected value to 0
 *
 * Limelight: not fitted yet, to be added later.
 */
@TeleOp(name = "33541: Shooter Bot", group = "33541")
public class ShooterBot33541 extends LinearOpMode {

    // ---------------- Hardware names ----------------
    private static final String SHOOTER_NAME = "shooter";
    private static final String INTAKE_NAME = "intake";
    private static final String SUPPLY_NAME = "supply";
    private static final String BLOCKER_NAME = "ballin";
    private static final String FLOWER1_NAME = "flower1";
    private static final String FLOWER2_NAME = "flower2";

    // ---------------- Shooter ----------------
    /** 5203 1:1 (6000 RPM): 28 encoder ticks per revolution. Flywheel is chained 1:1. */
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double SHOOTER_MAX_RPM = 6000.0;
    private static final double SHOOTER_START_RPM = 3000.0;
    private static final double SHOOTER_RPM_STEP = 250.0;

    // ---------------- Supply ----------------
    /** 5203 5.2:1 (1150 RPM): 145.1 encoder ticks per output revolution. */
    private static final double SUPPLY_TICKS_PER_REV = 145.1;

    // ---------------- Tuned gains (simulator, tools/shooter-sim) ----------------
    // Shooter PIDF: RPM error -> power at 12 V.
    private static final double SHOOTER_KP = 0.046939;
    private static final double SHOOTER_KI = 0.000351;
    private static final double SHOOTER_KD = 0.0013222;
    private static final double SHOOTER_KF = 0.0000821;
    // Supply PIDF: supply output RPM error -> power at 12 V.
    private static final double SUPPLY_KP = 0.002378;
    private static final double SUPPLY_KI = 0.000870;
    private static final double SUPPLY_KD = 0.0;
    private static final double SUPPLY_KF = 0.0005714;
    /** Supply never brakes while feeding, so it doesn't drag on a ball the flywheel has grabbed. */
    private static final double SUPPLY_MIN_POWER = 0.0;
    /** Supply RPM while shooting, before pacing. */
    private static final double FEED_RPM = 719;
    /** Supply RPM while collecting with the shooter off. */
    private static final double COLLECT_RPM = 1000;
    /** Pacing: full feed when shooter is within GATE_HI of target, stopped at GATE_LO below. */
    private static final double GATE_HI = -0.004;
    private static final double GATE_LO = 0.066;
    /** Extra shooter power while feeding at full pace. */
    private static final double FEED_BOOST = 0.041;
    private static final double GAIN_STEP = 1.25;

    // ---------------- Ball blocker servo ----------------
    /** Where the blocker sits at START. */
    private static final double BLOCKER_START = 0.0;
    /** The other end of the blocker's travel; it never goes past this. */
    private static final double BLOCKER_OTHER = 0.4;

    // ---------------- Flower servos ----------------
    /**
     * Flower position at START. flower2 is reversed, so the same value puts flower1 at 0 and
     * flower2 at 1, and every move makes them turn opposite ways (mirrored).
     */
    private static final double FLOWER_START = 0.0;
    private static final double FLOWER_OTHER = 0.58; // flowers move 0.58 from start

    // ---------------- Driving ----------------
    private static final double STICK_DEADZONE = 0.05;
    private static final double TRIGGER_DEADZONE = 0.05;

    private static final String[] TUNE_NAMES = {"Shooter P", "Shooter I", "Shooter D", "Shooter F",
            "Supply P", "Supply I", "Supply F", "Feed RPM"};

    @Override
    public void runOpMode() {
        MecanumDrive drive = new MecanumDrive(hardwareMap);
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        DcMotorEx supply = hardwareMap.get(DcMotorEx.class, SUPPLY_NAME);
        Servo blocker = hardwareMap.get(Servo.class, BLOCKER_NAME);
        Servo flower1 = hardwareMap.get(Servo.class, FLOWER1_NAME);
        Servo flower2 = hardwareMap.get(Servo.class, FLOWER2_NAME);

        // Read every hub sensor once per loop (one bulk read), so the PIDF loops run faster.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Intake and supply spin opposite ways for the same command.
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        supply.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        supply.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE); // holds the balls when stopped

        // Our own PIDF loops set the power; encoders are still read for velocity.
        for (DcMotorEx m : new DcMotorEx[]{shooter, intake, supply}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        ShooterFeedController.Gains g = new ShooterFeedController.Gains();
        g.shooterKP = SHOOTER_KP; g.shooterKI = SHOOTER_KI; g.shooterKD = SHOOTER_KD; g.shooterKF = SHOOTER_KF;
        g.supplyKP = SUPPLY_KP; g.supplyKI = SUPPLY_KI; g.supplyKD = SUPPLY_KD; g.supplyKF = SUPPLY_KF;
        g.supplyMinPower = SUPPLY_MIN_POWER;
        g.feedRpm = FEED_RPM; g.collectRpm = COLLECT_RPM;
        g.gateHi = GATE_HI; g.gateLo = GATE_LO; g.boost = FEED_BOOST;
        ShooterFeedController ctrl = new ShooterFeedController(g);
        final double[] tuneDefaults = {SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF,
                SUPPLY_KP, SUPPLY_KI, SUPPLY_KF, FEED_RPM};
        int selected = 0;

        // Setting a direction doesn't move a servo, so nothing moves during INIT.
        blocker.setDirection(Servo.Direction.REVERSE);
        flower1.setDirection(Servo.Direction.FORWARD);
        flower2.setDirection(Servo.Direction.REVERSE); // mirrored to flower1

        double shooterTargetRpm = SHOOTER_START_RPM;
        boolean shooterOn = false;
        boolean blockerAtStart = true;
        boolean flowersAtStart = true;
        double supplyNoMotion = 0; // seconds the supply was powered but didn't move

        boolean lastB = false, lastY = false, lastX = false, lastUp = false, lastDown = false;
        boolean last2Left = false, last2Right = false, last2Up = false, last2Down = false, last2X = false;

        telemetry.addLine("33541 Shooter Bot ready - press START");
        telemetry.addLine("Hold A at any time for EMERGENCY STOP");
        telemetry.update();

        waitForStart();

        // Servos go to their start positions once START is pressed.
        blocker.setPosition(BLOCKER_START);
        flower1.setPosition(FLOWER_START);
        flower2.setPosition(FLOWER_START);

        ElapsedTime loopTimer = new ElapsedTime();
        double voltage = battery.getVoltage();

        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();

            for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
                hub.clearBulkCache();
            }
            voltage = 0.9 * voltage + 0.1 * battery.getVoltage();
            double shooterRpm = shooter.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV;
            double supplyRpm = supply.getVelocity() * 60.0 / SUPPLY_TICKS_PER_REV;

            // ---------------- Live tuning (gamepad2, works even during E-STOP) ----------------
            if (gamepad2.dpad_right && !last2Right) selected = (selected + 1) % TUNE_NAMES.length;
            if (gamepad2.dpad_left && !last2Left) selected = (selected + TUNE_NAMES.length - 1) % TUNE_NAMES.length;
            if (gamepad2.dpad_up && !last2Up) {
                double v = getTune(ctrl, selected);
                setTune(ctrl, selected, v == 0 ? tuneDefaults[selected] : v * GAIN_STEP);
            }
            if (gamepad2.dpad_down && !last2Down) {
                setTune(ctrl, selected, getTune(ctrl, selected) / GAIN_STEP);
            }
            if (gamepad2.x && !last2X) setTune(ctrl, selected, 0);
            last2Right = gamepad2.dpad_right;
            last2Left = gamepad2.dpad_left;
            last2Up = gamepad2.dpad_up;
            last2Down = gamepad2.dpad_down;
            last2X = gamepad2.x;

            boolean eStop = gamepad1.a;

            if (eStop) {
                // ---------------- EMERGENCY STOP ----------------
                // Everything stops and all other buttons are ignored until A is released.
                // Servos stay where they are. On release, the shooter goes back to its
                // previous on/off state.
                drive.stop();
                ctrl.reset();
                shooter.setPower(0);
                intake.setPower(0);
                supply.setPower(0);
            } else {
                // ---------------- Edge-triggered buttons ----------------
                if (gamepad1.b && !lastB) shooterOn = !shooterOn;

                if (gamepad1.dpad_up && !lastUp) {
                    shooterTargetRpm = Range.clip(shooterTargetRpm + SHOOTER_RPM_STEP, 0, SHOOTER_MAX_RPM);
                }
                if (gamepad1.dpad_down && !lastDown) {
                    shooterTargetRpm = Range.clip(shooterTargetRpm - SHOOTER_RPM_STEP, 0, SHOOTER_MAX_RPM);
                }

                if (gamepad1.y && !lastY) {
                    blockerAtStart = !blockerAtStart;
                    blocker.setPosition(blockerAtStart ? BLOCKER_START : BLOCKER_OTHER);
                }

                if (gamepad1.x && !lastX) {
                    flowersAtStart = !flowersAtStart;
                    double pos = flowersAtStart ? FLOWER_START : FLOWER_OTHER;
                    flower1.setPosition(pos);
                    flower2.setPosition(pos);
                }

                // ---------------- Chassis ----------------
                double forward = deadzone(-gamepad1.left_stick_y); // stick Y is negative when pushed up
                // Strafe and turn are negated: on this robot they came out backwards while
                // forward/back was right (usually means left and right motors are swapped
                // in the configuration).
                double strafe = deadzone(-gamepad1.left_stick_x);
                double turn = deadzone(-gamepad1.right_stick_x);
                drive.drive(forward, strafe, turn);

                // ---------------- Shooter + supply + intake ----------------
                boolean feed = gamepad1.right_trigger > TRIGGER_DEADZONE;
                boolean reverse = gamepad1.left_trigger > TRIGGER_DEADZONE;
                if (feed && reverse) { feed = false; reverse = false; } // both at once: stop
                ctrl.update(dt, shooterOn, shooterTargetRpm, feed, reverse, shooterRpm, supplyRpm, voltage);
                shooter.setPower(ctrl.shooterPower);
                supply.setPower(ctrl.supplyPower);
                intake.setPower(ctrl.intakePower);
            }

            lastB = gamepad1.b;
            lastY = gamepad1.y;
            lastX = gamepad1.x;
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;

            // Supply powered but not turning for half a second: encoder unplugged or jammed.
            supplyNoMotion = (ctrl.supplyPower > 0.5 && Math.abs(supplyRpm) < 1) ? supplyNoMotion + dt : 0;

            // ---------------- Telemetry: current settings ----------------
            if (eStop) {
                telemetry.addLine("!!! EMERGENCY STOP - release A to continue !!!");
                telemetry.addLine();
            }
            if (supplyNoMotion > 0.5) {
                telemetry.addLine("!! Supply not moving: check its encoder cable or a jam !!");
            }
            telemetry.addData("Controls", "Sticks=drive  RT=feed  LT=reverse  B=shooter");
            telemetry.addData("", "Dpad U/D=shooter RPM  Y=blocker  X=flowers  A=E-STOP");
            telemetry.addLine();
            telemetry.addData("Shooter", "%s | target %.0f RPM | actual %.0f RPM%s",
                    shooterOn ? "ON" : "OFF", shooterTargetRpm, shooterRpm,
                    ctrl.ready && !eStop ? " | READY" : "");
            telemetry.addData("Shooter power", "%.2f  (F %.2f  P %.2f  I %.2f  D %.2f)",
                    ctrl.shooterPower, ctrl.shooterPid.getF(), ctrl.shooterPid.getP(),
                    ctrl.shooterPid.getI(), ctrl.shooterPid.getD());
            telemetry.addData("Supply", "target %.0f RPM | actual %.0f RPM | power %.2f",
                    ctrl.supplyTargetRpm, supplyRpm, ctrl.supplyPower);
            telemetry.addData("Feed pace", "%.0f%%%s", ctrl.feedFactor * 100,
                    feedWaiting(ctrl, gamepad1.right_trigger > TRIGGER_DEADZONE, shooterOn)
                            ? " (waiting for shooter)" : "");
            telemetry.addData("Tune (gp2)", "%s = %.6f", TUNE_NAMES[selected], getTune(ctrl, selected));
            telemetry.addData("Shooter current", "%.2f A", shooter.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("Battery / loop", "%.2f V | %.0f Hz", voltage, dt > 0 ? 1.0 / dt : 0);
            telemetry.addData("Ball blocker", "%.2f", blockerAtStart ? BLOCKER_START : BLOCKER_OTHER);
            telemetry.addData("Flowers", "%s (flower1 %.2f, flower2 mirrored)",
                    flowersAtStart ? "start" : "moved", flowersAtStart ? FLOWER_START : FLOWER_OTHER);
            telemetry.addData("Drive LF / RF", "%.2f / %.2f",
                    drive.leftFront.getPower(), drive.rightFront.getPower());
            telemetry.addData("Drive LB / RB", "%.2f / %.2f",
                    drive.leftBack.getPower(), drive.rightBack.getPower());
            telemetry.update();
        }

        drive.stop();
        shooter.setPower(0);
        intake.setPower(0);
        supply.setPower(0);
    }

    private static boolean feedWaiting(ShooterFeedController ctrl, boolean feedHeld, boolean shooterOn) {
        return feedHeld && shooterOn && ctrl.feedFactor < 1;
    }

    private static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0.0 : value;
    }

    private static double getTune(ShooterFeedController c, int index) {
        switch (index) {
            case 0: return c.shooterPid.kP;
            case 1: return c.shooterPid.kI;
            case 2: return c.shooterPid.kD;
            case 3: return c.shooterPid.kF;
            case 4: return c.supplyPid.kP;
            case 5: return c.supplyPid.kI;
            case 6: return c.supplyPid.kF;
            default: return c.gains.feedRpm;
        }
    }

    private static void setTune(ShooterFeedController c, int index, double value) {
        switch (index) {
            case 0: c.shooterPid.kP = value; break;
            case 1: c.shooterPid.kI = value; break;
            case 2: c.shooterPid.kD = value; break;
            case 3: c.shooterPid.kF = value; break;
            case 4: c.supplyPid.kP = value; break;
            case 5: c.supplyPid.kI = value; break;
            case 6: c.supplyPid.kF = value; break;
            default: c.gains.feedRpm = value; break;
        }
    }
}
