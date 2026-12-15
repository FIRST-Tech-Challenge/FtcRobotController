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

import org.firstinspires.ftc.teamcode.control.PIDFController;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;

/**
 * Team 33541 shooter bot TeleOp, clean version: the shooter is the only closed loop (PIDF on
 * flywheel RPM). Intake and supply run on plain power.
 *
 * Hardware (names must match the active robot configuration):
 *   LF, LB, RF, RB    - mecanum chassis motors (see MecanumDrive)
 *   "shooter"         - goBILDA 5203 1:1 flywheel motor, PIDF on RPM
 *   "intake"          - goBILDA 5203, spins opposite to "supply"
 *   "supply"          - goBILDA 5203 5.2:1
 *   "ballin"          - ball blocker servo; travels 0.0 to 0.4
 *   "flower1"         - left flower servo; goes to 0 at START, moves to 0.58
 *   "flower2"         - right flower servo, mirrored to flower1
 *
 * Controls (gamepad1):
 *   Left stick       - drive forward/back (Y) and strafe left/right (X)
 *   Right stick X    - turn
 *   Right trigger    - hold: intake + supply forward
 *   Left trigger     - hold: intake + supply reverse (clear a jam)
 *   B                - shooter on/off
 *   Dpad up/down     - shooter target speed +/- 250 RPM
 *   Y                - ball blocker: toggle between 0.0 and 0.4
 *   X                - flowers: toggle between start and 0.58 of travel
 *   A                - EMERGENCY STOP: hold to stop every motor; release to carry on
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
    /** 5203 1:1 (6000 RPM): 28 encoder ticks per revolution. */
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double SHOOTER_MAX_RPM = 6000.0;
    private static final double SHOOTER_START_RPM = 3000.0;
    private static final double SHOOTER_RPM_STEP = 250.0;
    private static final double READY_TOLERANCE = 0.03; // within 3% of target

    // Shooter PIDF: RPM error -> motor power at 12 V (scaled for the battery voltage).
    private static final double SHOOTER_KP = 0.00135107;
    private static final double SHOOTER_KI = 0.00818694;
    private static final double SHOOTER_KD = 0.00000642087;
    private static final double SHOOTER_KF = 0.000170902;
    private static final double SHOOTER_I_LIMIT = 0.15;   // most power the I term may add
    private static final double SHOOTER_I_ZONE = 250;     // only integrate within 250 RPM
    private static final double SHOOTER_D_FILTER = 0.7;   // smooths the noisy derivative
    private static final double NOMINAL_VOLTAGE = 12.0;

    // ---------------- Intake + supply (plain power) ----------------
    private static final double FEED_POWER = 1.0;
    private static final double REVERSE_POWER = -1.0;

    // ---------------- Servos ----------------
    private static final double BLOCKER_START = 0.0;
    private static final double BLOCKER_OTHER = 0.4;
    /** flower2 is reversed, so the same value mirrors flower1. */
    private static final double FLOWER_START = 0.0;
    private static final double FLOWER_OTHER = 0.58;

    // ---------------- Driving ----------------
    private static final double STICK_DEADZONE = 0.05;
    private static final double TRIGGER_DEADZONE = 0.05;

    @Override
    public void runOpMode() {
        MecanumDrive drive = new MecanumDrive(hardwareMap);
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        DcMotorEx supply = hardwareMap.get(DcMotorEx.class, SUPPLY_NAME);
        Servo blocker = hardwareMap.get(Servo.class, BLOCKER_NAME);
        Servo flower1 = hardwareMap.get(Servo.class, FLOWER1_NAME);
        Servo flower2 = hardwareMap.get(Servo.class, FLOWER2_NAME);

        // One bulk read per loop, so the shooter PIDF runs fast.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // our PIDF sets the power

        // Intake and supply spin opposite ways for the same command.
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        supply.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        supply.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE); // holds the balls when stopped
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        supply.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // PID output is "power at 12 V"; it's scaled for the battery and then clipped to 1, so
        // the cap here is above 1 to let a charged battery still reach full power.
        PIDFController shooterPid = new PIDFController(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF,
                0.0, NOMINAL_VOLTAGE / 6.0, SHOOTER_I_LIMIT, SHOOTER_I_ZONE, SHOOTER_D_FILTER);

        blocker.setDirection(Servo.Direction.REVERSE);
        flower1.setDirection(Servo.Direction.FORWARD);
        flower2.setDirection(Servo.Direction.REVERSE);

        double shooterTargetRpm = SHOOTER_START_RPM;
        boolean shooterOn = false;
        boolean blockerAtStart = true;
        boolean flowersAtStart = true;
        boolean lastB = false, lastY = false, lastX = false, lastUp = false, lastDown = false;

        telemetry.addLine("33541 Shooter Bot (clean) ready - press START");
        telemetry.addLine("Hold A at any time for EMERGENCY STOP");
        telemetry.update();

        waitForStart();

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

            boolean eStop = gamepad1.a;
            double shooterPower = 0, feedPower = 0;

            if (eStop) {
                // Everything stops until A is released; servos stay where they are.
                drive.stop();
                shooterPid.reset();
            } else {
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

                // Chassis. Strafe and turn are negated: on this robot they came out backwards.
                drive.drive(deadzone(-gamepad1.left_stick_y), deadzone(-gamepad1.left_stick_x),
                        deadzone(-gamepad1.right_stick_x));

                // Shooter: PIDF on RPM, scaled for the battery, never driven backwards.
                if (shooterOn && shooterTargetRpm > 0) {
                    double comp = NOMINAL_VOLTAGE / Math.max(voltage, 6.0);
                    shooterPower = Range.clip(shooterPid.update(shooterTargetRpm, shooterRpm, dt) * comp, 0.0, 1.0);
                } else {
                    shooterPid.reset();
                }

                // Intake + supply: plain power.
                boolean feed = gamepad1.right_trigger > TRIGGER_DEADZONE;
                boolean reverse = gamepad1.left_trigger > TRIGGER_DEADZONE;
                if (feed && !reverse) feedPower = FEED_POWER;
                else if (reverse && !feed) feedPower = REVERSE_POWER;
            }
            shooter.setPower(shooterPower);
            intake.setPower(feedPower);
            supply.setPower(feedPower);

            lastB = gamepad1.b;
            lastY = gamepad1.y;
            lastX = gamepad1.x;
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;

            boolean ready = shooterOn && Math.abs(shooterTargetRpm - shooterRpm) <= shooterTargetRpm * READY_TOLERANCE;
            if (eStop) {
                telemetry.addLine("!!! EMERGENCY STOP - release A to continue !!!");
                telemetry.addLine();
            }
            telemetry.addData("Controls", "Sticks=drive  RT=feed  LT=reverse  B=shooter");
            telemetry.addData("", "Dpad U/D=shooter RPM  Y=blocker  X=flowers  A=E-STOP");
            telemetry.addLine();
            telemetry.addData("Shooter", "%s | target %.0f RPM | actual %.0f RPM%s",
                    shooterOn ? "ON" : "OFF", shooterTargetRpm, shooterRpm, ready && !eStop ? " | READY" : "");
            telemetry.addData("Shooter power", "%.2f  (F %.2f  P %.2f  I %.2f  D %.2f)", shooterPower,
                    shooterPid.getF(), shooterPid.getP(), shooterPid.getI(), shooterPid.getD());
            telemetry.addData("Intake + supply", "%.2f", feedPower);
            telemetry.addData("Battery / loop", "%.2f V | %.0f Hz", voltage, dt > 0 ? 1.0 / dt : 0);
            telemetry.addData("Ball blocker", "%.2f", blockerAtStart ? BLOCKER_START : BLOCKER_OTHER);
            telemetry.addData("Flowers", flowersAtStart ? "start" : "moved");
            telemetry.update();
        }

        drive.stop();
        shooter.setPower(0);
        intake.setPower(0);
        supply.setPower(0);
    }

    private static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0.0 : value;
    }
}
