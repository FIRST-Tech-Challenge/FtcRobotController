
package org.firstinspires.ftc.teamcode.Testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.PwmControl;

@TeleOp(name = "Turret Incremental Test")
public class TurretRisingEdgeTest extends LinearOpMode {

    private ServoImplEx turretServo;

    // Button tracking
    private boolean lastA = false;
    private boolean lastB = false;

    // Servo position
    private double position = 0.5;

    // Amount to move per button press
    private static final double STEP = 0.05;

    @Override
    public void runOpMode() {

        // Initialize turret servo
        turretServo = hardwareMap.get(
                ServoImplEx.class,
                "turretServo"
        );

        // Set PWM range
        turretServo.setPwmRange(
                new PwmControl.PwmRange(500, 2500)
        );

        // Set starting position
        turretServo.setPosition(position);

        telemetry.addLine("Turret Incremental Test");
        telemetry.addLine("A = Increase position");
        telemetry.addLine("B = Decrease position");
        telemetry.addData("Starting Position", position);
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // A: Increase position (rising edge)
            if (gamepad1.a && !lastA) {
                position += STEP;
                position = Math.min(position, 0.95);
                turretServo.setPosition(position);
            }

            // B: Decrease position (rising edge)
            if (gamepad1.b && !lastB) {
                position -= STEP;
                position = Math.max(position, 0.05);
                turretServo.setPosition(position);
            }

            // Update button states
            lastA = gamepad1.a;
            lastB = gamepad1.b;

            // Telemetry
            telemetry.addData("Servo Position", "%.3f", position);
            telemetry.addData("Step Size", STEP);
            telemetry.addData("At Maximum", position >= 1.0);
            telemetry.addData("At Minimum", position <= 0.0);
            telemetry.update();
        }
    }
}
