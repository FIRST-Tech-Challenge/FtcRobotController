package org.firstinspires.ftc.teamcode.Testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.PwmControl;

@TeleOp(name = "Turret Servo Test")
public class TurretServoTest extends LinearOpMode {

    private ServoImplEx turretServo;

    private double position = 0.5;

    @Override
    public void runOpMode() {

        turretServo = hardwareMap.get(
                ServoImplEx.class, "turretServo"
        );

        turretServo.setPwmRange(
                new PwmControl.PwmRange(500, 2500)
        );

        turretServo.setPosition(position);

        telemetry.addLine("Axon MAX MK2 Test");
        telemetry.addLine("A = Center");
        telemetry.addLine("D-pad Left = Decrease");
        telemetry.addLine("D-pad Right = Increase");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            if (gamepad1.a) {
                position = 0.5;
            }

            if (gamepad1.dpad_left) {
                position -= 0.001;
            }

            if (gamepad1.dpad_right) {
                position += 0.001;
            }

            position = Math.max(0.0, Math.min(1.0, position));

            turretServo.setPosition(position);

            telemetry.addData("Position", position);
            telemetry.addData("Approx. Angle",
                    (position - 0.5) * 360);
            telemetry.update();
        }
    }
}