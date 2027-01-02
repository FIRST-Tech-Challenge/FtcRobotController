package org.firstinspires.ftc.teamcode.Modules;

import static org.firstinspires.ftc.teamcode.Modules.RobotConfig.FLOWER_SERVO_DOWN_POSITION;
import static org.firstinspires.ftc.teamcode.Modules.RobotConfig.FLOWER_SERVO_UP_POSITION;
import static org.firstinspires.ftc.teamcode.Modules.RobotConfig.INTAKE_POWER;
import static org.firstinspires.ftc.teamcode.Modules.RobotConfig.SORTER_SERVO_POWER;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class IntakeV3 {
    private DcMotor intakeMotor;
    private Servo flowerServo;
    private CRServo sorterServo;
    private double currentServoPosition = FLOWER_SERVO_UP_POSITION;
    private boolean lastTriggerState = false;
    private boolean motorIsSpinning = false;
    private boolean lastButtonState = false;

    public IntakeV3(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        flowerServo = hardwareMap.get(Servo.class, "flowerServo");
        sorterServo = hardwareMap.get(CRServo.class, "sortingServo");
        flowerServo.setDirection(Servo.Direction.REVERSE);
        flowerServo.setPosition(FLOWER_SERVO_UP_POSITION);
    }

    public void startIntake() {
        intakeMotor.setPower(INTAKE_POWER);
        sorterServo.setPower(SORTER_SERVO_POWER);
    }

    public void reverseIntake() {
        intakeMotor.setPower(-INTAKE_POWER);
        sorterServo.setPower(-SORTER_SERVO_POWER);
    }

    public void stopIntake() {
        intakeMotor.setPower(0.0);
        sorterServo.setPower(0.0);
    }

    public void moveFlowerUp() {
        currentServoPosition = FLOWER_SERVO_UP_POSITION;
        flowerServo.setPosition(currentServoPosition);
    }

    public void moveFlowerDown() {
        currentServoPosition = FLOWER_SERVO_DOWN_POSITION;
        flowerServo.setPosition(currentServoPosition);
    }

    public void update(Gamepad gamepad) {
        boolean currentButtonState = gamepad.left_bumper;
        if (currentButtonState && !lastButtonState) {
            motorIsSpinning = !motorIsSpinning;
        }
        lastButtonState = currentButtonState;

        if (gamepad.right_bumper) {
            reverseIntake();
        } else if (motorIsSpinning) {
            startIntake();
        } else {
            stopIntake();
        }

        boolean currentTriggerState = gamepad.left_trigger > 0.5;
        if (currentTriggerState && !lastTriggerState) {
            if (currentServoPosition == FLOWER_SERVO_DOWN_POSITION) {
                moveFlowerUp();
            } else {
                moveFlowerDown();
            }
        }
        lastTriggerState = currentTriggerState;
    }
}
