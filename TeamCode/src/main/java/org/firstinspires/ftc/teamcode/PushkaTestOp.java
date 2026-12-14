package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name="PushkaTestOp",group="TeleOp")
public class PushkaTestOp extends LinearOpMode {
    private DcMotor motorPushka = null;
    private DcMotor motorPushka1 = null;
    private CRServo servoPushka = null;

    private boolean motorIsOn = false;
    private boolean motorIsOn1 = false;
    private boolean servoIsOn = false;

    boolean xWasPressed = false;
    boolean yWasPressed = false;
    boolean bWasPressed = false;


    @Override
    public void runOpMode() {

        motorPushka = hardwareMap.get(DcMotor.class, "motor0");
        motorPushka1 = hardwareMap.get(DcMotor.class, "motor1");
        servoPushka = hardwareMap.get(CRServo.class, "servoHold");
        motorPushka.setDirection(DcMotor.Direction.REVERSE);
        motorPushka1.setDirection(DcMotor.Direction.REVERSE);
        servoPushka.setDirection(CRServo.Direction.REVERSE);
        motorPushka.setPower(0);
        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.y && !yWasPressed) {
                servoIsOn = !servoIsOn;
            }
            yWasPressed = gamepad1.y;
            if (servoIsOn) {
                servoPushka.setPower(1.0);
            } else {
                servoPushka.setPower(0.0);
            }


            if (gamepad1.x && !xWasPressed) {
                motorIsOn = !motorIsOn;
            }
            xWasPressed = gamepad1.x;
            if (motorIsOn) {
                motorPushka.setPower(1.0);
            } else {
                motorPushka.setPower(0.0);
            }

            if (gamepad1.b && !bWasPressed) {
                motorIsOn1 = !motorIsOn1;
            }
            bWasPressed = gamepad1.b;
            if (motorIsOn1) {
                motorPushka1.setPower(1.0);
            } else {
                motorPushka1.setPower(0.0);
            }
        }
    }
}
