package org.firstinspires.ftc.teamcode.learningfiles;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.acmerobotics.roadrunner.Pose2d;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

@TeleOp(name="PodborPushkaMoveTeleOp", group = "TeleOp")
public class PodborPushkaMoveTeleOp extends OpMode {

    // Моторы колёс
    private DcMotor leftBackMotor = null;
    private DcMotor rightFrontMotor = null;
    private DcMotor rightBackMotor = null;
    private DcMotor leftFrontMotor = null;

    // Мотор и серва пушки
    private DcMotor motorPushka = null;
    boolean bWasPressed = false;
    private boolean motorPushkaIsOn = false;
    private double motorPushkaPower = 1.0;
    private boolean dpadRightWasPressed = false;
    private boolean dpadLeftWasPressed = false;

    private Servo servoPushka = null;
    private int servoPushkaPosition = 0;
    private boolean rightBumperWasPressed = false;
    private boolean leftBumperWasPressed = false;

    // Мотор и серва туннеля
    private DcMotor motorTunnel = null;
    boolean aWasPressed = false;
    private boolean motorTunnelIsOn = false;

    private CRServo servoTunnel = null;
    boolean yWasPressed = false;
    private boolean servoTunnelIsOn = false;

    private int motortunnelDirection = 1;
    private int servoTunnelDirection = 1;

    // Одометрия

    private MecanumDrive drive;


    public void init() {

        // Моторы колёс
        leftBackMotor = hardwareMap.get(DcMotor.class, "leftBack");
        leftFrontMotor = hardwareMap.get(DcMotor.class, "leftFront");
        rightFrontMotor = hardwareMap.get(DcMotor.class, "rightFront");
        rightBackMotor = hardwareMap.get(DcMotor.class, "rightBack");

        leftBackMotor.setDirection(DcMotor.Direction.REVERSE);
        rightBackMotor.setDirection(DcMotor.Direction.FORWARD);
        leftFrontMotor.setDirection(DcMotor.Direction.REVERSE);
        rightFrontMotor.setDirection(DcMotor.Direction.FORWARD);

        //  Мотор и серва пушки
        motorPushka = hardwareMap.get(DcMotor.class, "motorPushka");
        motorPushka.setDirection(DcMotor.Direction.FORWARD);
        motorPushka.setPower(0);

        servoPushka = hardwareMap.get(Servo.class, "servoPushka");
        servoPushka.setDirection(Servo.Direction.REVERSE);
        servoPushka.setPosition(0.0);

        // Мотор и серва туннеля
        motorTunnel = hardwareMap.get(DcMotor.class, "motorTunnel");
        motorTunnel.setDirection(DcMotor.Direction.REVERSE);
        motorTunnel.setPower(0);

        servoTunnel = hardwareMap.get(CRServo.class, "servoTunnel");
        servoTunnel.setDirection(CRServo.Direction.FORWARD);
        servoTunnel.setPower(0);

        // Одометрия
        double startX = 0;                          // X в дюймах
        double startY = 0;                          // Y в дюймах
        double startHeadingRad = Math.toRadians(0); // Угол в радианах

        Pose2d initialPose = new Pose2d(startX, startY, startHeadingRad);
        drive = new MecanumDrive(hardwareMap, initialPose);
    }
    @Override
    public void loop() {

        // Управление передвижением с геймпада
        double left_stick_y = gamepad1.left_stick_y;
        double left_stick_x = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        leftBackMotor.setPower(left_stick_x + left_stick_y - rotate);
        leftFrontMotor.setPower(left_stick_y - left_stick_x - rotate);
        rightFrontMotor.setPower(left_stick_x + left_stick_y + rotate);
        rightBackMotor.setPower(left_stick_y - left_stick_x + rotate);

        // Мотор и серва пушки
        if (gamepad1.b && !bWasPressed) {
            motorPushkaIsOn = !motorPushkaIsOn;
        }
        bWasPressed = gamepad1.b;
        if (motorPushkaIsOn) {
            motorPushka.setPower(motorPushkaPower);
        } else {
            motorPushka.setPower(0.0);
        }

        if (gamepad1.dpad_right && !dpadRightWasPressed) {
            motorPushkaPower = Math.min(1.0, motorPushkaPower + 0.1);
        }
        dpadRightWasPressed = gamepad1.dpad_right;

        if (gamepad1.dpad_left && !dpadLeftWasPressed) {
            motorPushkaPower = Math.max(0.0, motorPushkaPower - 0.1);
        }
        dpadLeftWasPressed = gamepad1.dpad_left;


        if (gamepad1.right_bumper && !rightBumperWasPressed) {
            servoPushkaPosition = Math.min(4, servoPushkaPosition + 1);
        }
        rightBumperWasPressed = gamepad1.right_bumper;

        if (gamepad1.left_bumper && !leftBumperWasPressed) {
            servoPushkaPosition = Math.max(0, servoPushkaPosition - 1);
        }
        leftBumperWasPressed = gamepad1.left_bumper;
        servoPushka.setPosition(servoPushkaPosition * 0.25);

        // Мотор и серва туннеля
        if (gamepad1.dpad_up) {
            motortunnelDirection = -1;
            servoTunnelDirection = -1;
        } else {
            motortunnelDirection = 1;
            servoTunnelDirection = 1;
        }

        if (gamepad1.a && !aWasPressed) {
            motorTunnelIsOn = !motorTunnelIsOn;
        }
        aWasPressed = gamepad1.a;

        if (motorTunnelIsOn) {
            motorTunnel.setPower(1.0 * motortunnelDirection);
        } else {
            motorTunnel.setPower(0.0);
        }


        if (gamepad1.y && !yWasPressed) {
            servoTunnelIsOn = !servoTunnelIsOn;
        }
        yWasPressed = gamepad1.y;

        if (servoTunnelIsOn) {
            servoTunnel.setPower(1.0 * servoTunnelDirection);
        } else {
            servoTunnel.setPower(0.0);
        }

        // Одометрия
        drive.updatePoseEstimate();
        Pose2d currentPose = drive.localizer.getPose();

        // Вывод данных
        telemetry.addData("X (сантиметры)", "%.2f", currentPose.position.x * 2,54);
        telemetry.addData("Y (сантиметры)", "%.2f", currentPose.position.y * 2,54);
        telemetry.addData("Угол (градусы)", "%.1f°", Math.toDegrees(currentPose.heading.toDouble()));
        telemetry.addData("", "");
        telemetry.addData("Поворот сервы пушки", servoPushkaPosition * 0.25);
        telemetry.addData("Мощность мотора пушки", motorPushkaPower);
        telemetry.update();
    }
}