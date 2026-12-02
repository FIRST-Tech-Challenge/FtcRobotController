package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * BIOBUZZ - Basic Autonomous
 *
 * Encoder-based autonomous for a 4-motor mecanum drivetrain.
 * Hardware config names (set these in the Driver Station config):
 *   frontLeft, frontRight, backLeft, backRight
 *
 * Tune the constants below for your robot before running.
 */
@Autonomous(name = "BIOBUZZ Auto", group = "BIOBUZZ")
public class BioBuzzAuto extends LinearOpMode {

    // ---- Drivetrain constants (tune these!) ----
    // goBILDA 312 RPM Yellow Jacket = 537.7 ticks/rev. REV HD Hex 20:1 = 560.
    static final double TICKS_PER_REV   = 537.7;
    static final double WHEEL_DIAMETER_IN = 3.78;   // goBILDA 96mm mecanum wheel
    static final double GEAR_RATIO      = 1.0;      // output (wheel) speed / motor speed
    static final double TICKS_PER_INCH  =
            (TICKS_PER_REV * GEAR_RATIO) / (WHEEL_DIAMETER_IN * Math.PI);
    static final double STRAFE_MULTIPLIER = 1.1;    // mecanum strafing slips a bit
    static final double TRACK_WIDTH_IN  = 15.0;     // distance between left & right wheels

    static final double DRIVE_SPEED = 0.5;
    static final double TURN_SPEED  = 0.4;

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private final ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {
        frontLeft  = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft   = hardwareMap.get(DcMotor.class, "backLeft");
        backRight  = hardwareMap.get(DcMotor.class, "backRight");

        // Reverse one side so positive power drives forward. Flip if your robot goes backwards.
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        telemetry.addData("Status", "BIOBUZZ ready - press START");
        telemetry.update();

        waitForStart();
        runtime.reset();

        // ================= AUTONOMOUS PATH =================
        // Edit this sequence for your game strategy.
        drive(24, DRIVE_SPEED, 4.0);     // forward 24 in
        sleep(250);
        turn(90, TURN_SPEED, 3.0);       // turn right 90 deg
        sleep(250);
        strafe(12, DRIVE_SPEED, 3.0);    // strafe right 12 in
        sleep(250);
        drive(-6, DRIVE_SPEED, 2.0);     // back up 6 in (park)
        // ====================================================

        telemetry.addData("Status", "Done (%.1fs)", runtime.seconds());
        telemetry.update();
    }

    /** Drive forward (+) or backward (-) in inches. */
    private void drive(double inches, double speed, double timeoutS) {
        int t = (int) Math.round(inches * TICKS_PER_INCH);
        move(t, t, t, t, speed, timeoutS);
    }

    /** Strafe right (+) or left (-) in inches. */
    private void strafe(double inches, double speed, double timeoutS) {
        int t = (int) Math.round(inches * TICKS_PER_INCH * STRAFE_MULTIPLIER);
        move(t, -t, -t, t, speed, timeoutS);
    }

    /** Turn right (+) or left (-) in degrees, estimated from track width. */
    private void turn(double degrees, double speed, double timeoutS) {
        double arcInches = Math.PI * TRACK_WIDTH_IN * (degrees / 360.0);
        int t = (int) Math.round(arcInches * TICKS_PER_INCH);
        move(t, -t, t, -t, speed, timeoutS);
    }

    /** Move each wheel a relative number of ticks using RUN_TO_POSITION. */
    private void move(int fl, int fr, int bl, int br, double speed, double timeoutS) {
        if (!opModeIsActive()) return;

        frontLeft.setTargetPosition(frontLeft.getCurrentPosition() + fl);
        frontRight.setTargetPosition(frontRight.getCurrentPosition() + fr);
        backLeft.setTargetPosition(backLeft.getCurrentPosition() + bl);
        backRight.setTargetPosition(backRight.getCurrentPosition() + br);

        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            m.setPower(Math.abs(speed));
        }

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < timeoutS
                && (frontLeft.isBusy() || frontRight.isBusy()
                || backLeft.isBusy() || backRight.isBusy())) {
            telemetry.addData("Target", "FL %d  FR %d  BL %d  BR %d",
                    frontLeft.getTargetPosition(), frontRight.getTargetPosition(),
                    backLeft.getTargetPosition(), backRight.getTargetPosition());
            telemetry.addData("Current", "FL %d  FR %d  BL %d  BR %d",
                    frontLeft.getCurrentPosition(), frontRight.getCurrentPosition(),
                    backLeft.getCurrentPosition(), backRight.getCurrentPosition());
            telemetry.update();
        }

        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setPower(0);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }
}
