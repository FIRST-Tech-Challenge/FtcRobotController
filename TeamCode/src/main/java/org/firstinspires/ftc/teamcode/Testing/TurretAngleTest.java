
package org.firstinspires.ftc.teamcode.Testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Modules.Turret;

@TeleOp(name = "Turret Angle Test")
public class TurretAngleTest extends LinearOpMode {

    private Turret turret;

    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastX = false;
    private boolean lastY = false;

    private double targetAngle = 0;

    @Override
    public void runOpMode() {

        turret = new Turret(hardwareMap);

        // Initialize at zero
        turret.setAngle(0);

        telemetry.addLine("TURRET ANGLE TEST");
        telemetry.addLine("X = 0 degrees");
        telemetry.addLine("Y = +45 degrees");
        telemetry.addLine("A = +90 degrees");
        telemetry.addLine("B = -90 degrees");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // A: +90 degrees
            if (gamepad1.a && !lastA) {
                targetAngle = 90;
                turret.setAngle(targetAngle);
            }

            // B: -90 degrees
            if (gamepad1.b && !lastB) {
                targetAngle = -90;
                turret.setAngle(targetAngle);
            }

            // X: Zero degrees
            if (gamepad1.x && !lastX) {
                targetAngle = 0;
                turret.setAngle(targetAngle);
            }

            // Y: +45 degrees
            if (gamepad1.y && !lastY) {
                targetAngle = 45;
                turret.setAngle(targetAngle);
            }

            // Update button states
            lastA = gamepad1.a;
            lastB = gamepad1.b;
            lastX = gamepad1.x;
            lastY = gamepad1.y;

            telemetry.addData("Target Angle", targetAngle);
            telemetry.addData(
                    "Servo Position",
                    "%.4f",
                    turret.getPosition()
            );

            telemetry.update();
        }
    }
}
