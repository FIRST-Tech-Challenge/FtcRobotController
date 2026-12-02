package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "TeleOp (guaranteed)")
public class TeleOpMeet1 extends LinearOpMode {

    private static final double FEED_POWER = 0.6;
    private static final double RPS_TOLERANCE = 0.10;

    private DcMotor frontLeft, frontRight, backLeft, backRight, intakeMotor;
    private DcMotorEx shooterMotor;
    private CRServo pollenGate;

    private double targetRPS = 0.53;
    private boolean wasShooterReady = false;

    @Override
    public void runOpMode() {
        // Hardware configuration
        frontLeft = hardwareMap.get(DcMotor.class, "fL");
        frontRight = hardwareMap.get(DcMotor.class, "fR");
        backLeft = hardwareMap.get(DcMotor.class, "bL");
        backRight = hardwareMap.get(DcMotor.class, "bR");
        intakeMotor = hardwareMap.get(DcMotor.class, "intake");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter");

        // Continuous-rotation feeder: stopped during INIT.
        pollenGate = hardwareMap.get(CRServo.class, "pollenGate");
        pollenGate.setDirection(DcMotorSimple.Direction.FORWARD);
        pollenGate.setPower(0.0);

        // Original motor-direction settings
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        // Drive modes
        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Braking
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        boolean intakeForward = true;
        boolean lastLeftDpad = false;

        telemetry.addData("Status", "Ready");
        telemetry.addData("Feeder", "Hold A to feed; release A to stop");
        telemetry.update();

        try {
            waitForStart();

            while (opModeIsActive()) {
                // DRIVING
                double y = -gamepad1.left_stick_y;
                double x = -gamepad1.left_stick_x;
                double rx = gamepad1.right_stick_x;

                double denominator = Math.max(
                        Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);

                double fl = (y + x + rx) / denominator;
                double bl = (y - x + rx) / denominator;
                double fr = (y - x - rx) / denominator;
                double br = (y + x - rx) / denominator;

                frontLeft.setPower(fl);
                backLeft.setPower(bl);
                frontRight.setPower(fr);
                backRight.setPower(br);

                // INTAKE DIRECTION TOGGLE
                boolean reverseIntake = gamepad1.y;

                if (reverseIntake) {
                    intakeMotor.setPower(-1.0);
                } else if (gamepad1.right_bumper) {
                    intakeMotor.setPower(1.0);
                } else {
                    intakeMotor.setPower(0.0);
                }
                // SHOOTER: hold right trigger to spin at 51 RPS.
                boolean shooterOn = gamepad1.right_trigger > 0.2;

                if (shooterOn) {
                    shooterMotor.setVelocity(
                            targetRPS * 360.0, AngleUnit.DEGREES);
                } else {
                    shooterMotor.setPower(0.0);
                }

                double currentRPS = Math.abs(
                        shooterMotor.getVelocity(AngleUnit.DEGREES)) / 360.0;

                double minRPS = targetRPS * (1.0 - RPS_TOLERANCE);
                double maxRPS = targetRPS * (1.0 + RPS_TOLERANCE);

                boolean shooterReady = shooterOn
                        && currentRPS >= minRPS
                        && currentRPS <= maxRPS;

// Hold A to feed forward; hold B to reverse.
                boolean reversing = gamepad1.b;
                boolean feeding = gamepad1.a && !reversing;

                double feederPower = reversing ? -FEED_POWER
                        : (feeding ? FEED_POWER : 0.0);

                pollenGate.setPower(feederPower);

                // TELEMETRY
                telemetry.addData("Joystick Y", y);
                telemetry.addData("Joystick X", x);
                telemetry.addData("Joystick RX", rx);
                telemetry.addData("Front Left Power", fl);
                telemetry.addData("Front Right Power", fr);
                telemetry.addData("Back Left Power", bl);
                telemetry.addData("Back Right Power", br);
                telemetry.addData("Intake Forward", intakeForward);
                telemetry.addData("Target RPS", targetRPS);
                telemetry.addData("Actual RPS", currentRPS);
                telemetry.addData("Shooter Ready", shooterReady);
                telemetry.addData("Feeding (A held)", feeding);
                telemetry.addData("Feeder Power", pollenGate.getPower());
                telemetry.update();

                idle();
            }
        } finally {
            // Stop everything when the OpMode ends.
            frontLeft.setPower(0.0);
            frontRight.setPower(0.0);
            backLeft.setPower(0.0);
            backRight.setPower(0.0);
            intakeMotor.setPower(0.0);
            shooterMotor.setPower(0.0);
            pollenGate.setPower(0.0);
        }
    }
}