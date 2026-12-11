package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;

/**
 * Team 33541 shooter bot TeleOp.
 *
 * Hardware (names must match the active robot configuration):
 *   LF, LB, RF, RB    - mecanum chassis motors (see MecanumDrive)
 *   "shooter"         - goBILDA 5203 flywheel, velocity control
 *   "intake"          - goBILDA 5203, spins opposite to "supply"
 *   "supply"          - goBILDA 5203, feeds the shooter
 *   "ballin"          - ball blocker servo that holds the 4 balls back; travels 0.0 to 0.5
 *   "flower1"         - left flower servo (pollen); goes to 0 at START, moves to 0.7
 *   "flower2"         - right flower servo, mirrored to flower1; goes to 1 at START, moves to 0.3
 *
 * Controls (gamepad1):
 *   Left stick       - drive forward/back (Y) and strafe left/right (X)
 *   Right stick X    - turn
 *   Right trigger    - hold: run intake + supply together at full speed
 *   Left trigger     - hold: reverse intake + supply together (clear a jam)
 *   B                - shooter on/off
 *   Dpad up/down     - shooter target speed +/- 250 RPM
 *   Y                - ball blocker: toggle between 0.0 and 0.5
 *   X                - flowers: toggle between start and 0.7 of travel
 *   A                - EMERGENCY STOP: hold to stop every motor; release to carry on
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
    /**
     * Encoder ticks per OUTPUT shaft revolution of the shooter motor. The 5203 encoder gives
     * 28 counts per motor revolution, multiplied by the gearbox ratio:
     * 1:1 (6000 RPM) = 28, 3.7:1 (1620 RPM) = 103.8, 5.2:1 (1150 RPM) = 145.1.
     */
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double SHOOTER_MAX_RPM = 6000.0;
    private static final double SHOOTER_START_RPM = 3000.0;
    private static final double SHOOTER_RPM_STEP = 250.0;
    /** Shooter counts as "READY" when within this fraction of the target. */
    private static final double SHOOTER_READY_TOLERANCE = 0.05;

    // ---------------- Intake / supply ----------------
    private static final double FEED_POWER = 1.0;

    // ---------------- Ball blocker servo ----------------
    /** Where the blocker sits at START. */
    private static final double BLOCKER_START = 0.0;
    /** The other end of the blocker's travel; it never goes past this. */
    private static final double BLOCKER_OTHER = 0.5;

    // ---------------- Flower servos ----------------
    /**
     * Flower position at START. flower2 is reversed, so the same value puts flower1 at 0 and
     * flower2 at 1, and every move makes them turn opposite ways (mirrored).
     */
    private static final double FLOWER_START = 0.0;
    private static final double FLOWER_OTHER = 0.7; // flowers move 0.7 from start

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

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Intake and supply spin opposite ways for the same command.
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        supply.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotorEx m : new DcMotorEx[]{intake, supply}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // Setting a direction doesn't move a servo, so nothing moves during INIT.
        blocker.setDirection(Servo.Direction.REVERSE);
        flower1.setDirection(Servo.Direction.FORWARD);
        flower2.setDirection(Servo.Direction.REVERSE); // mirrored to flower1

        double shooterTargetRpm = SHOOTER_START_RPM;
        boolean shooterOn = false;
        boolean blockerAtStart = true;
        boolean flowersAtStart = true;

        boolean lastB = false, lastY = false, lastX = false, lastUp = false, lastDown = false;

        telemetry.addLine("33541 Shooter Bot ready - press START");
        telemetry.addLine("Hold A at any time for EMERGENCY STOP");
        telemetry.update();

        waitForStart();

        // Servos go to their start positions once START is pressed.
        blocker.setPosition(BLOCKER_START);
        flower1.setPosition(FLOWER_START);
        flower2.setPosition(FLOWER_START);

        while (opModeIsActive()) {
            boolean eStop = gamepad1.a;

            if (eStop) {
                // ---------------- EMERGENCY STOP ----------------
                // Everything stops and all other buttons are ignored until A is released.
                // Servos stay where they are. On release, the shooter goes back to its
                // previous on/off state.
                drive.stop();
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

                // ---------------- Shooter ----------------
                if (shooterOn) {
                    shooter.setVelocity(rpmToTicksPerSec(shooterTargetRpm));
                } else {
                    shooter.setPower(0); // FLOAT: flywheel coasts down
                }

                // ---------------- Intake / supply (always full speed, always together) ----------------
                boolean run = gamepad1.right_trigger > TRIGGER_DEADZONE;
                boolean reverse = gamepad1.left_trigger > TRIGGER_DEADZONE;
                double feedPower;
                if (run && !reverse) {
                    feedPower = FEED_POWER;
                } else if (reverse && !run) {
                    feedPower = -FEED_POWER;
                } else {
                    feedPower = 0; // neither, or both at once
                }
                intake.setPower(feedPower);
                supply.setPower(feedPower);
            }

            lastB = gamepad1.b;
            lastY = gamepad1.y;
            lastX = gamepad1.x;
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;

            // ---------------- Telemetry: current settings ----------------
            double shooterRpm = ticksPerSecToRpm(shooter.getVelocity());
            boolean shooterReady = shooterOn && !eStop
                    && Math.abs(shooterRpm - shooterTargetRpm) <= shooterTargetRpm * SHOOTER_READY_TOLERANCE;

            if (eStop) {
                telemetry.addLine("!!! EMERGENCY STOP - release A to continue !!!");
                telemetry.addLine();
            }
            telemetry.addData("Controls", "Sticks=drive  RT=feed  LT=reverse  B=shooter");
            telemetry.addData("", "Dpad U/D=shooter RPM  Y=blocker  X=flowers  A=E-STOP");
            telemetry.addLine();
            telemetry.addData("Shooter", "%s | target %.0f RPM | actual %.0f RPM%s",
                    shooterOn ? "ON" : "OFF", shooterTargetRpm, shooterRpm,
                    shooterReady ? " | READY" : "");
            telemetry.addData("Shooter current", "%.2f A", shooter.getCurrent(CurrentUnit.AMPS));
            double feedNow = intake.getPower();
            telemetry.addData("Intake + supply", feedNow > 0 ? "RUNNING"
                                               : feedNow < 0 ? "REVERSE" : "stopped");
            telemetry.addData("Ball blocker", "%.2f", blockerAtStart ? BLOCKER_START : BLOCKER_OTHER);
            telemetry.addData("Flowers", "%s (flower1 %.1f, flower2 mirrored)",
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

    private static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0.0 : value;
    }

    private static double rpmToTicksPerSec(double rpm) {
        return rpm * SHOOTER_TICKS_PER_REV / 60.0;
    }

    private static double ticksPerSecToRpm(double ticksPerSec) {
        return ticksPerSec * 60.0 / SHOOTER_TICKS_PER_REV;
    }
}
