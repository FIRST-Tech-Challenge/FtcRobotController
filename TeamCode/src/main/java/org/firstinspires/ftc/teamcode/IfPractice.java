package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Disabled
@TeleOp
public class IfPractice extends OpMode {

    @Override
    public void init() {

    }

    @Override
    public void loop() {
        double leftY = gamepad1.left_stick_y;

        if (leftY < 0) {
            telemetry.addData("Left Stick0","is Negative");
        }
        else if (leftY > 0.5) {
            telemetry.addData("Left Stick", "is greater than 50%");
            /* the "if" will only work if it comes before both next if statement; can have as many else statements if you want, but you need to be careful of the order of
             the condition, some may not run if the first statement is true
             also have to be wary of too many and code will be difficult to parse through
             */
        }
        else if (leftY > 0) {
            telemetry.addData("Left Stick", "is greater than 0");
        }
        else {
            telemetry.addData("Left Stick", "is Zero!");
        }
        telemetry.addData("Left Stick value", leftY);
    }
}

/* More decisions can be made with logic gates ---
AND = && ...eg. if (leftY < 0.5 && leftY > 0) {
OR = || ...eg. if (leftY < 0.5 || righty > 0) {
MOT = ! ...eg. if (!clawClosed) {


EXAMPLE for "deadZone"

@Override
public void loop() {
    double leftY = gamepas1.left_stick_y:

    if (leftY < 0.1 && leftY > -0.1) {
        telemetry.addData ("Left Stick", " In Dead Zone");
    }

    telemetry.addData ("Left Stick Value", leftY);


EXAMPLE for "turbo button", if the button is not pressed
 multiply the motor speed by 0.5, otherwise, use the standard speed

@Override
public void loop() {
    double motorSpeed = gamepas1.left_stick_y:

    if (!gamepad1.a) {
        motorSpeed *= 0.5; //motorSpeed = motorSpeed * 0.5
    }

    telemetry.addData ("Left Stick Value", motorSpeed);
}
 */
