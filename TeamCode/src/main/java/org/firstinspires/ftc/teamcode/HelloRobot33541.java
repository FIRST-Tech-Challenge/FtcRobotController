package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Team 33541 first-run check. Needs no motors or sensors: it only shows gamepad input and
 * elapsed time on the Driver Station, so it proves the build -> deploy -> run pipeline works.
 */
@TeleOp(name = "33541: Hello Robot", group = "33541")
public class HelloRobot33541 extends LinearOpMode {

    @Override
    public void runOpMode() {
        ElapsedTime runtime = new ElapsedTime();

        telemetry.addData("Status", "Initialized - team 33541");
        telemetry.update();

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {
            telemetry.addData("Run time", "%.1f s", runtime.seconds());
            telemetry.addData("Left stick", "x=%.2f  y=%.2f", gamepad1.left_stick_x, gamepad1.left_stick_y);
            telemetry.addData("Right stick", "x=%.2f  y=%.2f", gamepad1.right_stick_x, gamepad1.right_stick_y);
            telemetry.addData("A / B / X / Y", "%b %b %b %b", gamepad1.a, gamepad1.b, gamepad1.x, gamepad1.y);
            telemetry.update();
        }
    }
}
