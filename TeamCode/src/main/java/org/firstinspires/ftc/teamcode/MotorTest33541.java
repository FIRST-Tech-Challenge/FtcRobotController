package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Team 33541 single-motor test for the motor named "test" in the active robot configuration.
 *
 * Controls (gamepad1):
 *   Left stick Y  - variable power (push up = forward)
 *   A             - hold for +50% power
 *   B             - hold for -50% power
 *   X             - reverse motor direction (press once to toggle)
 *   Y             - reset encoder to 0
 */
@TeleOp(name = "33541: Motor Test", group = "33541")
public class MotorTest33541 extends LinearOpMode {

    private static final String MOTOR_NAME = "test";

    @Override
    public void runOpMode() {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        boolean reversed = false;
        boolean lastX = false;
        boolean lastY = false;

        telemetry.addData("Motor", "\"%s\" found - press START", MOTOR_NAME);
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Toggle direction on X press (edge-triggered so holding X doesn't flicker).
            if (gamepad1.x && !lastX) {
                reversed = !reversed;
                motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE
                                            : DcMotorSimple.Direction.FORWARD);
            }
            lastX = gamepad1.x;

            // Reset encoder on Y press.
            if (gamepad1.y && !lastY) {
                motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            lastY = gamepad1.y;

            double power;
            if (gamepad1.a) {
                power = 0.5;
            } else if (gamepad1.b) {
                power = -0.5;
            } else {
                power = -gamepad1.left_stick_y; // stick Y is negative when pushed up
            }
            motor.setPower(power);

            telemetry.addData("Controls", "L-stick=power  A=+50%%  B=-50%%  X=reverse  Y=zero enc");
            telemetry.addData("Direction", reversed ? "REVERSE" : "FORWARD");
            telemetry.addData("Power", "%.2f", power);
            telemetry.addData("Encoder", motor.getCurrentPosition());
            telemetry.addData("Velocity", "%.0f ticks/s", motor.getVelocity());
            telemetry.addData("Current", "%.2f A", motor.getCurrent(
                    org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS));
            telemetry.update();
        }

        motor.setPower(0);
    }
}
