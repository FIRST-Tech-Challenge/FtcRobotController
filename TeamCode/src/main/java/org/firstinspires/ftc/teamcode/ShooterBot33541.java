package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Team 33541 shooter bot: three goBILDA 5203 (Yellow Jacket) motors named "shooter",
 * "intake" and "supply" in the active robot configuration.
 *
 * Intake + supply: both always get the same power command, but "supply" is set to the
 * opposite direction, so the two spin in opposite (inverted) ways.
 *
 * Shooter: velocity control (RUN_USING_ENCODER) at a target RPM, and it coasts when off
 * instead of braking, so the flywheel isn't jerked to a stop.
 *
 * Servo: a positional servo named "servo". The left stick moves it; let go and it holds
 * (brakes at) its current position, because the last commanded position is kept.
 *
 * Controls (gamepad1):
 *   Left stick Y     - move servo (push up = toward max); release to hold position
 *   Right trigger    - intake + supply IN  (power scales with how far you pull it)
 *   Left trigger     - intake + supply OUT (reverse, to clear a jam)
 *   A                - toggle intake + supply on/off at the set speed
 *   Dpad up/down     - intake/supply set speed +/- 10%
 *   Left bumper      - hold to run only "intake" at the set speed
 *   Right bumper     - hold to run only "supply" at the set speed
 *   X                - flip which way "supply" spins relative to "intake"
 *   B                - toggle shooter on/off
 *   Dpad right/left  - shooter target +/- 250 RPM
 */
@TeleOp(name = "33541: Shooter Bot", group = "33541")
public class ShooterBot33541 extends LinearOpMode {

    private static final String SHOOTER_NAME = "shooter";
    private static final String INTAKE_NAME = "intake";
    private static final String SUPPLY_NAME = "supply";
    private static final String SERVO_NAME = "servo";

    /** Servo travel limits (0.0-1.0). Narrow these if the mechanism hits a hard stop. */
    private static final double SERVO_MIN = 0.0;
    private static final double SERVO_MAX = 1.0;
    /** Where the servo goes when START is pressed. */
    private static final double SERVO_START = 1.0;
    /** How far the servo moves per second at full stick. */
    private static final double SERVO_SPEED_PER_SEC = 0.6;
    private static final double STICK_DEADZONE = 0.05;

    /**
     * Encoder ticks per OUTPUT shaft revolution of the shooter motor. The 5203 encoder gives
     * 28 counts per motor revolution, multiplied by the gearbox ratio:
     * 1:1 (6000 RPM) = 28, 3.7:1 (1620 RPM) = 103.8, 5.2:1 (1150 RPM) = 145.1.
     */
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double SHOOTER_MAX_RPM = 6000.0;
    private static final double SHOOTER_RPM_STEP = 250.0;
    /** Shooter counts as "READY" when within this fraction of the target. */
    private static final double SHOOTER_READY_TOLERANCE = 0.05;

    private static final double TRIGGER_DEADZONE = 0.05;

    @Override
    public void runOpMode() {
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        DcMotorEx supply = hardwareMap.get(DcMotorEx.class, SUPPLY_NAME);
        Servo servo = hardwareMap.get(Servo.class, SERVO_NAME);

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Same command, opposite rotation.
        boolean supplyOpposite = true;
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        supply.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotorEx m : new DcMotorEx[]{intake, supply}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // Reversed: position p is sent to the servo as 1 - p. This doesn't move it during INIT.
        servo.setDirection(Servo.Direction.REVERSE);

        double feedSpeed = 0.8;
        boolean feedRunning = false;
        double shooterTargetRpm = 3000.0;
        boolean shooterOn = false;

        boolean lastA = false, lastB = false, lastX = false;
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false;

        telemetry.addData("Hardware", "\"%s\", \"%s\", \"%s\", \"%s\" found - press START",
                SHOOTER_NAME, INTAKE_NAME, SUPPLY_NAME, SERVO_NAME);
        telemetry.update();

        waitForStart();

        // Don't move the servo during INIT; send it to its start position once START is pressed.
        double servoPos = SERVO_START;
        servo.setPosition(servoPos);
        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();

            // ---------------- Servo ----------------
            // Stick changes the target; with the stick released the target stays put, so the
            // servo keeps holding (braking at) that position under load.
            double servoStick = -gamepad1.left_stick_y; // stick Y is negative when pushed up
            if (Math.abs(servoStick) > STICK_DEADZONE) {
                servoPos = Range.clip(servoPos + servoStick * SERVO_SPEED_PER_SEC * dt,
                        SERVO_MIN, SERVO_MAX);
            }
            servo.setPosition(servoPos);

            // ---------------- Edge-triggered buttons ----------------
            if (gamepad1.a && !lastA) feedRunning = !feedRunning;
            lastA = gamepad1.a;

            if (gamepad1.b && !lastB) shooterOn = !shooterOn;
            lastB = gamepad1.b;

            if (gamepad1.x && !lastX) {
                supplyOpposite = !supplyOpposite;
                supply.setDirection(supplyOpposite ? DcMotorSimple.Direction.FORWARD
                                                   : DcMotorSimple.Direction.REVERSE);
            }
            lastX = gamepad1.x;

            if (gamepad1.dpad_up && !lastUp) feedSpeed = Range.clip(feedSpeed + 0.1, 0.1, 1.0);
            lastUp = gamepad1.dpad_up;
            if (gamepad1.dpad_down && !lastDown) feedSpeed = Range.clip(feedSpeed - 0.1, 0.1, 1.0);
            lastDown = gamepad1.dpad_down;

            if (gamepad1.dpad_right && !lastRight) {
                shooterTargetRpm = Range.clip(shooterTargetRpm + SHOOTER_RPM_STEP, 0, SHOOTER_MAX_RPM);
            }
            lastRight = gamepad1.dpad_right;
            if (gamepad1.dpad_left && !lastLeft) {
                shooterTargetRpm = Range.clip(shooterTargetRpm - SHOOTER_RPM_STEP, 0, SHOOTER_MAX_RPM);
            }
            lastLeft = gamepad1.dpad_left;

            // ---------------- Shooter ----------------
            if (shooterOn) {
                shooter.setVelocity(rpmToTicksPerSec(shooterTargetRpm));
            } else {
                shooter.setPower(0); // FLOAT: flywheel coasts down
            }
            double shooterRpm = ticksPerSecToRpm(shooter.getVelocity());
            boolean shooterReady = shooterOn
                    && Math.abs(shooterRpm - shooterTargetRpm) <= shooterTargetRpm * SHOOTER_READY_TOLERANCE;

            // ---------------- Intake + supply (priority: triggers > bumpers > A toggle) ----------------
            double intakePower;
            double supplyPower;
            String feedMode;
            if (gamepad1.right_trigger > TRIGGER_DEADZONE) {
                intakePower = supplyPower = gamepad1.right_trigger;
                feedRunning = false;
                feedMode = "IN (trigger)";
            } else if (gamepad1.left_trigger > TRIGGER_DEADZONE) {
                intakePower = supplyPower = -gamepad1.left_trigger;
                feedRunning = false;
                feedMode = "OUT (trigger)";
            } else if (gamepad1.left_bumper || gamepad1.right_bumper) {
                intakePower = gamepad1.left_bumper ? feedSpeed : 0;
                supplyPower = gamepad1.right_bumper ? feedSpeed : 0;
                feedMode = "single motor";
            } else if (feedRunning) {
                intakePower = supplyPower = feedSpeed;
                feedMode = "ON (A toggle)";
            } else {
                intakePower = supplyPower = 0;
                feedMode = "stopped";
            }
            intake.setPower(intakePower);
            supply.setPower(supplyPower);

            // ---------------- Telemetry ----------------
            telemetry.addData("Controls", "B=shooter  Dpad L/R=RPM  RT=in  LT=out  A=feed on/off");
            telemetry.addData("", "Dpad U/D=feed speed  LB=intake only  RB=supply only  X=flip supply");
            telemetry.addData("", "L-stick Y=servo (release to hold)");
            telemetry.addLine();
            telemetry.addData("Servo", "%.3f %s", servoPos,
                    Math.abs(servoStick) > STICK_DEADZONE ? "(moving)" : "(holding)");
            telemetry.addData("Shooter", "%s | target %.0f RPM | actual %.0f RPM%s",
                    shooterOn ? "ON" : "OFF", shooterTargetRpm, shooterRpm,
                    shooterReady ? " | READY" : "");
            telemetry.addData("Shooter current", "%.2f A", shooter.getCurrent(CurrentUnit.AMPS));
            telemetry.addLine();
            telemetry.addData("Feed", "%s | set speed %.0f%%", feedMode, feedSpeed * 100);
            telemetry.addData("Supply dir", supplyOpposite ? "opposite of intake"
                                                           : "same as intake");
            addMotorTelemetry("Intake", intake, intakePower);
            addMotorTelemetry("Supply", supply, supplyPower);
            telemetry.update();
        }

        shooter.setPower(0);
        intake.setPower(0);
        supply.setPower(0);
    }

    private static double rpmToTicksPerSec(double rpm) {
        return rpm * SHOOTER_TICKS_PER_REV / 60.0;
    }

    private static double ticksPerSecToRpm(double ticksPerSec) {
        return ticksPerSec * 60.0 / SHOOTER_TICKS_PER_REV;
    }

    private void addMotorTelemetry(String label, DcMotorEx motor, double power) {
        telemetry.addData(label, "pwr %.2f | %.0f t/s | %.2f A",
                power, motor.getVelocity(), motor.getCurrent(CurrentUnit.AMPS));
    }
}
