package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;

@TeleOp //(name = "1. Turret Hardware Safe Test", group = "Test")
public class TurretHardwareTest extends OpMode {

    private CRServo turretServo;
    private DcMotorEx turretEncoder;
    private DigitalChannel limitSwitch;

    // Safe slow speed for testing (20% power)
    private static final double TEST_SPEED = 0.60;

    // 8192 ticks per rev for REV Through Bore Encoder (change if geared)
    private static final double TICKS_PER_DEGREE = 59.0 / 18.0;


    @Override
    public void init() {
        turretServo = hardwareMap.get(CRServo.class, "turret_servo");
        turretEncoder = hardwareMap.get(DcMotorEx.class, "turret_encoder");
        limitSwitch = hardwareMap.get(DigitalChannel.class, "turret_limit");

        turretServo.setDirection(DcMotorSimple.Direction.FORWARD);

        turretEncoder.setDirection(DcMotorSimple.Direction.FORWARD);
        turretEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        limitSwitch.setMode(DigitalChannel.Mode.INPUT);
    }


    @Override
    public void loop() {
        // Runs repeatedly after pressing INIT (before PLAY) so you can test sensors by hand
        displayDiagnostics(0.0, "WAITING FOR START (Safe to test switch & encoder by hand)");

        double servoPower = 0.0;
        String status = "IDLE (Hold LB or RB to jog slowly)";

        // Hold RIGHT BUMPER = slow positive direction
        if (gamepad1.right_bumper) {
            servoPower = TEST_SPEED;
            status = "JOGGING POSITIVE (+0.20)";
        }
        // Hold LEFT BUMPER = slow negative direction (stops automatically if limit pressed)
        else if (gamepad1.left_bumper) {
            if (isLimitPressed()) {
                servoPower = 0.0;
                status = "BLOCKED BY LIMIT SWITCH";
            } else {
                servoPower = -TEST_SPEED;
                status = "JOGGING NEGATIVE (-0.20)";
            }
        }

        // Press A to zero the encoder reading at current position
        if (gamepad1.a) {
            turretEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turretEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        turretServo.setPower(servoPower);
        displayDiagnostics(servoPower, status);
    }


    public void stop() {
        // Ensures servo stops immediately when you press STOP
        turretServo.setPower(0.0);
    }

    private void displayDiagnostics(double commandedPower, String status) {
        int ticks = turretEncoder.getCurrentPosition();
        double degrees = ticks / TICKS_PER_DEGREE;

        telemetry.addData("Status", status);
        telemetry.addLine("--------------------------------");
        telemetry.addData("1. LIMIT SWITCH Triggered", isLimitPressed() ? "YES (PRESSED)" : "no (open)");
        telemetry.addData("2. ENCODER Ticks", ticks);
        telemetry.addData("   ENCODER Approx Degrees", "%.1f deg (Press A to zero)", degrees);
        telemetry.addData("3. SERVO Commanded Power", "%.2f", commandedPower);
        telemetry.addLine("--------------------------------");
        telemetry.addLine("Controls: Hold LB (-), Hold RB (+), Press A (Zero Encoder)");
        telemetry.update();
    }

    private boolean isLimitPressed() {
        // REV DigitalChannel reads false when pressed/magnet detected
        return !limitSwitch.getState();
    }
}
