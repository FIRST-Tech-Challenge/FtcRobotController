package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;


import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;

@Autonomous(name="auto", group = "Autonomous")
public class auto extends OpMode {

    // моторы колес
    private DcMotor leftBackMotor = null;
    private DcMotor rightFrontMotor = null;
    private DcMotor rightBackMotor = null;
    private DcMotor leftFrontMotor = null;

    // мотор и серва пушки
    private DcMotor motorPushka = null;
    private Servo servoPushka = null;
    private double motorPushkaPower = 1.0;
    private int servoPushkaPosition = 0;

    //мотор и серва внутрянки
    private DcMotor motorTunnel = null;
    private CRServo servoTunnel = null;

    // Одометрия и April tags(qwen, я не успела с этим разобраться, так что все ПРОВЕРИТЬ!)
    private AprilTagLocator tagLocator;
    private FieldState fieldState;
    private MecanumDrive drive;

    //Таймер и шаги(для управления последовательностью)
    private ElapsedTime timer = new ElapsedTime();
    private int step = 0;

    //определение высоты
    private boolean isHeightDetermined = false;

    private static final int TICKS_FOR_90_DEGREES = 1700; // сколько тиков для поворота на 90°
    private static final int TICKS_PER_INCH = 53;         // сколько тиков на 1 дюйм
    private static final double MOVE_DISTANCE_INCHES = 72.0;





    @Override
    public void init() {
        leftBackMotor = hardwareMap.get(DcMotor.class, "leftBack");
        leftFrontMotor = hardwareMap.get(DcMotor.class, "leftFront");
        rightFrontMotor = hardwareMap.get(DcMotor.class, "rightFront");
        rightBackMotor = hardwareMap.get(DcMotor.class, "rightBack");

        leftBackMotor.setDirection(DcMotor.Direction.REVERSE);
        rightBackMotor.setDirection(DcMotor.Direction.FORWARD);
        leftFrontMotor.setDirection(DcMotor.Direction.REVERSE);
        rightFrontMotor.setDirection(DcMotor.Direction.FORWARD);

        motorPushka = hardwareMap.get(DcMotor.class, "motorPushka");
        motorPushka.setDirection(DcMotor.Direction.FORWARD);
        motorPushka.setPower(0);

        servoPushka = hardwareMap.get(Servo.class, "servoPushka");
        servoPushka.setDirection(Servo.Direction.REVERSE);
        servoPushka.setPosition(0.0);

        motorTunnel = hardwareMap.get(DcMotor.class, "motorTunnel");
        motorTunnel.setDirection(DcMotor.Direction.REVERSE);
        motorTunnel.setPower(0);

        servoTunnel = hardwareMap.get(CRServo.class, "servoTunnel");
        servoTunnel.setDirection(CRServo.Direction.FORWARD);
        servoTunnel.setPower(0);

        //скатано с teleOp и qwen
        fieldState = new FieldState("Автоопределение высоты");
        fieldState.addTag(11, -61.0, -89.0, -61.0, -89.0, Math.toRadians(90));
        fieldState.addTag(12, -61.0, -45.0, -61.0, -45.0, Math.toRadians(90));
        fieldState.addTag(13, -61.0, 0.0, -61.0, 0.0, Math.toRadians(90));
        fieldState.addTag(14, 61.0, -89.0, 61.0, -89.0, Math.toRadians(90));
        fieldState.addTag(15, 61.0, -45.0, 61.0, -45.0, Math.toRadians(90));
        fieldState.addTag(16, 61.0, 0.0, 61.0, 0.0, Math.toRadians(90));
        fieldState.setHeightThreshold(18.0);

        tagLocator = new AprilTagLocator(hardwareMap, telemetry, fieldState, 0.0, 5.0, 10.0, 15.0);

        // Инициализируем RoadRunner (для точного движения потом)
        Pose2d initialPose = new Pose2d(0, 0, 0); // Стартовая позиция (можно уточнить)
        drive = new MecanumDrive(hardwareMap, initialPose);
    }



    @Override
    public void loop() {
        //обновление одометрии
        drive.updatePoseEstimate();

        //короче ждем пока pril tags считаються
        if (step == 0) {
            Pose2d cameraPose = tagLocator.getCorrectionPose();

            if (cameraPose != null) {
                isHeightDetermined = true;
                step = 1;
                timer.reset();
            }
        }
        else if (step == 1) {
            motorTunnel.setPower(1.0);  //проталкиваем шарики
            if (timer.seconds() >= 2.5) {  //примерное время проталкивания, если не хватает или наоборот много ПОМЕНЯТЬ!
                step = 2;
                timer.reset();
            }
        }
        else if (step == 2) {  //стреляем
            servoPushka.setPosition(servoPushkaPosition);
            motorPushka.setPower(motorPushkaPower);

            if (timer.seconds() >= 2.0) {  // пушка стреляет 2 секунды
                step = 3;
                timer.reset();
            }
        }
        else if (step == 3) {  //выключаем пушку и проталкивание
            motorPushka.setPower(0.0);
            motorTunnel.setPower(0.0);

            if (timer.seconds() >= 0.5) {
                step = 4;
                timer.reset();
            }
        }
        else if (step == 4) {
            servoTunnel.setPower(1.0);

            if (timer.seconds() >= 0.5) {
                step = 5;
                timer.reset();
            }
        }
        else if (step == 5) {
            //едем за шарами
            else if (step == 5) {

                step = 6;
                timer.reset();
            }
        }

        else if (step == 6) {
            if (!isMotorsBusy()) {
                stopAllMotors();
                step = 7;
            }
        }

        else if (step == 7) {
            telemetry.addData("Шаг 7", "Едем вперед 72 дюйма");
            startMoveForward();
            step = 8;
        }

        else if (step == 8) {
            if (!isMotorsBusy()) {
                stopAllMotors();
                step = 9;
        }

        else if (step == 9) {
            telemetry.addData("Шаг 9", "Возврат на старт");
            startMoveBackward();
            step = 10;
        }

        else if (step == 10) {
            if (!isMotorsBusy()) {
                stopAllMotors();

                step = 11;
            }
        }
    }

        private void startTurnLeft() {
            resetEncoders();
            int ticks = TICKS_FOR_90_DEGREES;
            setTargetPosition(ticks, -ticks, ticks, -ticks);
            setModeRunToPosition();
            setPower(0.5, 0.5, 0.5, 0.5);
        }

        private void startMoveForward() {
            resetEncoders();
            int ticks = (int) (MOVE_DISTANCE_INCHES * TICKS_PER_INCH);
            setTargetPosition(ticks, ticks, ticks, ticks);
            setModeRunToPosition();
            setPower(0.7, 0.7, 0.7, 0.7);
        }

        private void startMoveBackward() {
            resetEncoders();
            int ticks = (int) (MOVE_DISTANCE_INCHES * TICKS_PER_INCH);
            setTargetPosition(-ticks, -ticks, -ticks, -ticks);
            setModeRunToPosition();
            setPower(0.7, 0.7, 0.7, 0.7);
        }

        private void stopAllMotors() {
            setPower(0, 0, 0, 0);
            setModeRunWithoutEncoder();
        }

        // === ВСПОМОГАТЕЛЬНЫЕ МЕТОДЫ ЭНКОДЕРОВ ===

        private void resetEncoders() {
            leftFrontMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            rightFrontMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            leftBackMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            rightBackMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        }

        private void setTargetPosition(int lf, int rf, int lb, int rb) {
            leftFrontMotor.setTargetPosition(lf);
            rightFrontMotor.setTargetPosition(rf);
            leftBackMotor.setTargetPosition(lb);
            rightBackMotor.setTargetPosition(rb);
        }

        private void setModeRunToPosition() {
            leftFrontMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            rightFrontMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            leftBackMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            rightBackMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }

        private void setModeRunWithoutEncoder() {
            leftFrontMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            rightFrontMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            leftBackMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            rightBackMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        private void setPower(double lf, double rf, double lb, double rb) {
            leftFrontMotor.setPower(lf);
            rightFrontMotor.setPower(rf);
            leftBackMotor.setPower(lb);
            rightBackMotor.setPower(rb);
        }

        private boolean isMotorsBusy() {
            return leftFrontMotor.isBusy() || rightFrontMotor.isBusy()
                    || leftBackMotor.isBusy() || rightBackMotor.isBusy();
        }

        @Override
        public void stop() {
            stopAllMotors();
            motorPushka.setPower(0);
            motorTunnel.setPower(0);
            servoTunnel.setPower(0);
            if (tagLocator != null) {
                tagLocator.close();
            }

}
    }
}
