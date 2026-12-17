package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/*
 * AUTONOMOUS: SHOOT 4, DRIVE OFF THE WALL, TURN TOWARD THE LOADING ZONE  (added 2026-12-12)
 *
 * Setup on the field:
 *   - Intake end against the end wall, launcher pointing straight at our hive's UP cell.
 *   - 4 pollen loaded. Keep the robot still after pressing INIT (the gyro calibrates).
 *   - Pick the OpMode for the direction to turn after shooting (2026-12-16: no D-pad needed):
 *       "Auto LEFT: Shoot + Park"  (AutoShootParkLeft.java)
 *       "Auto RIGHT: Shoot + Park" (AutoShootParkRight.java)
 *     Both share all the code and settings in this file.
 *
 * What it does:
 *   1. Drives DRIVE_INCHES away from the wall, toward the hive (this earns LEAVE).
 *   2. Spins the launcher to LAUNCHER_VELOCITY and feeds all 4 pollen (sorter + intake).
 *      Then drives AFTER_SHOOT_DRIVE_INCHES more toward the hive.
 *   (2026-12-14: order swapped so it drives first, then shoots.)
 *   3. Turns TURN_DEGREES toward our loading zone.
 *   4. Drives ZONE_DRIVE_INCHES (launcher end first) into the loading zone (PARK). 0 = skip.
 *   Then it stops, and the Driver Hub loads the TeleOp automatically.
 *
 * Distances and the turn are measured with the Pinpoint odometry computer ("pinpoint").
 * If it isn't found, the robot uses timers instead (less accurate) and says so on the Driver Hub.
 */
// No @Autonomous here: this shared class does not appear on the Driver Hub.
// The LEFT and RIGHT OpModes extend it and only choose the turn direction.
public abstract class AutoShootAndPark extends LinearOpMode {

    // ======================= SETTINGS TO TUNE =======================
    static final int    LAUNCHER_VELOCITY = 350;   // ticks/s (team's tuned value)
    static final int    FEED_TOLERANCE = 50;    // feed only when within this of the target
    static final double SPINUP_MAX_SECONDS = 2.0;   // give up waiting for speed after this
    static final double SHOOT_SECONDS = 8.0;   // how long to feed (2026-12-14: was 5.0, only 2 of 4 balls shot)
    // false = after spin-up, feed the whole SHOOT_SECONDS no matter what (2026-12-14 fix:
    //         at low speeds like 350 the launcher can settle just under the tolerance, so the
    //         sorter never turned on). true = only feed while at speed, like the TeleOp.
    static final boolean FEED_ONLY_AT_SPEED = false;
    static final double SORTER_POWER = 1.0;    // flip to -1.0 if the sorter turns the wrong way
    // Intake power while shooting. In TeleOp the driver holds the intake trigger AND the code adds
    // 0.5, so the intake runs at full power. 0.5 alone may not push the balls up to the sorter.
    static final double FEED_INTAKE_POWER = 1.0;

    static final double DRIVE_INCHES = 7.5; // off the wall, toward the hive (done BEFORE shooting)
    static final double AFTER_SHOOT_DRIVE_INCHES = 10; // drive further toward the hive AFTER shooting (0 = skip)
    static final double DRIVE_POWER = 0.35;  // slow = accurate
    // +1 if "forward" on the driver's stick moves the robot AWAY from the wall (toward the hive).
    // If the robot drives INTO the wall, change this to -1.
    // 2026-12-14: set to -1. With the launcher facing the hive, +1 drove the robot into the wall.
    static final int    TOWARD_HIVE = -1;

    static final double TURN_DEGREES = 90;     // how far to turn toward the loading zone (always positive;
                                               // the LEFT/RIGHT OpMode picks the direction)
    static final double TURN_POWER = 0.30;
    static final double TURN_TOLERANCE_DEG  = 3;

    // After the turn, drive this far (launcher end first) into the loading zone for PARK.
    // ESTIMATE - measure on the field: from the robot's leading edge (after the turn) to the
    // loading zone tape, plus about 4 in so it's partly inside. Stop at least 2 in short of
    // the wall: touching the wall at the end of AUTO loses LEAVE (PARK still counts).
    // Set to 0 to skip this step.
    static final double ZONE_DRIVE_INCHES = 36;

    // Only used if the Pinpoint isn't found:
    static final double FALLBACK_DRIVE_SECONDS = 0.4;
    static final double FALLBACK_TURN_SECONDS = 0.7;
    // ================================================================

    private DcMotor leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive, intake;
    private DcMotorEx launcher;
    private CRServo sorterServo, leftIntakeServo, rightIntakeServo;
    private GoBildaPinpointDriver pinpoint;
    private final ElapsedTime timer = new ElapsedTime();

    private boolean turnLeft = true;   // set from turnsLeft() by the LEFT/RIGHT OpMode

    /** LEFT OpMode returns true, RIGHT OpMode returns false. */
    protected abstract boolean turnsLeft();

    @Override
    public void runOpMode() {
        // ---------- Hardware: same names and directions as the TeleOp ----------
        leftFrontDrive  = hardwareMap.get(DcMotor.class, "fl_wheel");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "fr_wheel");
        leftBackDrive   = hardwareMap.get(DcMotor.class, "bl_wheel");
        rightBackDrive  = hardwareMap.get(DcMotor.class, "br_wheel");
        intake          = hardwareMap.get(DcMotor.class, "intake");
        launcher        = hardwareMap.get(DcMotorEx.class, "launcher");
        sorterServo     = hardwareMap.get(CRServo.class, "sorter");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo= hardwareMap.get(CRServo.class, "right_intake_servo");

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.REVERSE);
        launcher.setDirection(DcMotor.Direction.REVERSE);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        sorterServo.setDirection(DcMotorSimple.Direction.REVERSE);
        stopAll();

        // ---------- Odometry ----------
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");
        if (pinpoint == null) pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "odo");
        if (pinpoint != null) {
            pinpoint.setOffsets(-84.0, -168.0, DistanceUnit.MM);   // goBILDA example values
            pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                                          GoBildaPinpointDriver.EncoderDirection.FORWARD);
            pinpoint.resetPosAndIMU();   // robot must be still
        }

        // ---------- INIT: choose turn direction, wait for START ----------
        while (!isStarted() && !isStopRequested()) {
            turnLeft = turnsLeft();
            telemetry.addLine("Code version: 2026-12-16 v6 (separate LEFT and RIGHT OpModes)");
            telemetry.addData("Turn toward loading zone", turnLeft ? "LEFT" : "RIGHT");
            telemetry.addData("Odometry", pinpoint != null ? "found" : "NOT FOUND - using timers");
            telemetry.addData("Launcher velocity setting", LAUNCHER_VELOCITY);
            telemetry.addLine("Keep the robot still. Press START when the match begins.");
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) return;

        // ---------- 1. Drive off the wall (LEAVE) ----------
        status("1. Driving " + DRIVE_INCHES + " in off the wall");
        driveStraight(DRIVE_INCHES, TOWARD_HIVE * DRIVE_POWER, FALLBACK_DRIVE_SECONDS);

        // ---------- 2. Shoot ----------
        status("2. Spinning up launcher");
        launcher.setVelocity(LAUNCHER_VELOCITY);
        timer.reset();
        while (opModeIsActive() && timer.seconds() < SPINUP_MAX_SECONDS
                && launcher.getVelocity() < LAUNCHER_VELOCITY - FEED_TOLERANCE) {
            telemetry.addData("Launcher velocity", "%.0f / %d", launcher.getVelocity(), LAUNCHER_VELOCITY);
            telemetry.update();
        }

        status("2. Shooting");
        timer.reset();
        while (opModeIsActive() && timer.seconds() < SHOOT_SECONDS) {
            boolean ready = launcher.getVelocity() >= LAUNCHER_VELOCITY - FEED_TOLERANCE;
            boolean feed = ready || !FEED_ONLY_AT_SPEED;
            sorterServo.setPower(feed ? SORTER_POWER : 0);
            setIntake(feed ? FEED_INTAKE_POWER : 0);
            telemetry.addData("Shooting", "%.1f of %.1f s", timer.seconds(), SHOOT_SECONDS);
            telemetry.addData("Launcher velocity", "%.0f / %d", launcher.getVelocity(), LAUNCHER_VELOCITY);
            telemetry.addData("At speed?", ready ? "YES" : "no");
            telemetry.addData("Sorter power", "%.1f", sorterServo.getPower());
            telemetry.update();
        }
        launcher.setVelocity(0);
        sorterServo.setPower(0);
        setIntake(0);

        // ---------- 2b. Drive further toward the hive after shooting (added 2026-12-14) ----------
        if (AFTER_SHOOT_DRIVE_INCHES > 0) {
            status("2b. Driving " + AFTER_SHOOT_DRIVE_INCHES + " in toward the hive");
            driveStraight(AFTER_SHOOT_DRIVE_INCHES, TOWARD_HIVE * DRIVE_POWER,
                          AFTER_SHOOT_DRIVE_INCHES / DRIVE_INCHES * FALLBACK_DRIVE_SECONDS);
        }

        // ---------- 3. Turn toward the loading zone ----------
        status("3. Turning " + (turnLeft ? "LEFT " : "RIGHT ") + TURN_DEGREES + " degrees");
        turn(turnLeft ? TURN_DEGREES : -TURN_DEGREES);

        // ---------- 4. Optional: drive into the loading zone ----------
        if (ZONE_DRIVE_INCHES > 0) {
            status("4. Driving into the loading zone");
            // Same direction as step 2 (launcher end first): after the turn, that end faces the zone.
            driveStraight(ZONE_DRIVE_INCHES, TOWARD_HIVE * DRIVE_POWER,
                          ZONE_DRIVE_INCHES / DRIVE_INCHES * FALLBACK_DRIVE_SECONDS);
        }

        stopAll();
        status("Done. Robot stopped.");
        while (opModeIsActive()) { sleep(50); }   // stay still until AUTO ends
    }

    // ---------------- helpers ----------------

    /** Drive straight (forward = +power) until the odometry says we've gone 'inches'. */
    private void driveStraight(double inches, double power, double fallbackSeconds) {
        timer.reset();
        if (pinpoint == null) {
            setDrive(power, 0);
            while (opModeIsActive() && timer.seconds() < fallbackSeconds) { idle(); }
            setDrive(0, 0);
            return;
        }
        pinpoint.update();
        Pose2D start = pinpoint.getPosition();
        double traveled = 0;
        setDrive(power, 0);
        double safetySeconds = 1.0 + inches / 10.0;   // stops even if the odometry stops counting
        while (opModeIsActive() && traveled < inches && timer.seconds() < safetySeconds) {
            pinpoint.update();
            Pose2D now = pinpoint.getPosition();
            traveled = Math.hypot(now.getX(DistanceUnit.INCH) - start.getX(DistanceUnit.INCH),
                                  now.getY(DistanceUnit.INCH) - start.getY(DistanceUnit.INCH));
            if (Double.isNaN(traveled)) traveled = 0;   // bad odometry reading: keep driving (safety timer still stops it)
            // Slow to half speed for the last 4 inches so it stops where we want.
            setDrive(inches - traveled < 4 ? power * 0.5 : power, 0);
            telemetry.addData("Distance", "%.1f of %.1f in", traveled, inches);
            telemetry.update();
        }
        setDrive(0, 0);
        telemetry.addData("Drove", "%.1f in (wanted %.1f) in %.1f s", traveled, inches, timer.seconds());
        telemetry.update();
        sleep(150);   // let the robot settle
    }

    /** Turn by 'degrees' (positive = left/counterclockwise) using the odometry gyro. */
    private void turn(double degrees) {
        timer.reset();
        if (pinpoint == null) {
            setDrive(0, degrees > 0 ? -TURN_POWER : TURN_POWER);
            while (opModeIsActive() && timer.seconds() < FALLBACK_TURN_SECONDS) { idle(); }
            setDrive(0, 0);
            return;
        }
        pinpoint.update();
        double target = pinpoint.getPosition().getHeading(AngleUnit.DEGREES) + degrees;
        while (opModeIsActive() && timer.seconds() < 3.0) {   // 3 s safety limit
            pinpoint.update();
            double heading = pinpoint.getPosition().getHeading(AngleUnit.DEGREES);
            double error = wrap(target - heading);             // + means still need to turn left
            if (Math.abs(error) < TURN_TOLERANCE_DEG) break;
            double power = Math.max(0.15, Math.min(TURN_POWER, Math.abs(error) / 60.0));
            // In our drive code, a positive "rotate" turns the robot RIGHT (like the right stick).
            setDrive(0, error > 0 ? -power : power);
            telemetry.addData("Heading", "%.1f  (target %.1f)", heading, wrap(target));
            telemetry.update();
        }
        setDrive(0, 0);
        sleep(150);
    }

    /** Same wheel math as mecanumDrive() in the TeleOp (no strafing). */
    private void setDrive(double forward, double rotate) {
        leftFrontDrive.setPower(forward + rotate);
        rightFrontDrive.setPower(-forward + rotate);
        leftBackDrive.setPower(forward + rotate);
        rightBackDrive.setPower(-forward + rotate);
    }

    private void setIntake(double power) {
        intake.setPower(power);
        leftIntakeServo.setPower(power);
        rightIntakeServo.setPower(power);
    }

    private void stopAll() {
        setDrive(0, 0);
        setIntake(0);
        sorterServo.setPower(0);
        launcher.setVelocity(0);
    }

    private void status(String s) {
        telemetry.addLine(s);
        telemetry.update();
    }

    private static double wrap(double deg) {
        while (deg > 180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }
}
