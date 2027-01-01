package org.firstinspires.ftc.teamcode.Testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Servo Range Test")
public class ServoRangeTest extends LinearOpMode {

    private Servo testServo;

    @Override
    public void runOpMode() {

        testServo = hardwareMap.get(
                Servo.class, "testServo"
        );

        telemetry.addLine("Servo Range Test");
        telemetry.addLine("A = Lowest position");
        telemetry.addLine("B = Highest position");
        telemetry.addLine("X = Center position");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            if (gamepad1.a) {
                testServo.setPosition(0.0);
            }

            if (gamepad1.b) {
                testServo.setPosition(1.0);
            }

            if (gamepad1.x) {
                testServo.setPosition(0.5);
            }

            telemetry.addData(
                    "Position", testServo.getPosition()
            );

            telemetry.update();
        }
    }
}