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


    // Метод поворота на угол (в градусах). Положительное число = влево, отрицательное = вправо
    private void turnDegrees(double degrees) {
        // Сбрасываем энкодеры всех моторов в 0
        resetEncoders();

        // Рассчитываем, сколько тиков нужно проехать для поворота
        // Это примерное значение, его нужно будет подстроить под твоего робота!
        // Обычно для поворота на 90 градусов нужно около 1500-2000 тиков (зависит от робота)
        int ticksFor90Degrees = 1700; // <-- ПОДСТРОЙ ЭТО ЧИСЛО ПОД СВОЕГО РОБОТА
        int targetTicks = (int)(ticksFor90Degrees * (degrees / 90.0));

        // Задаем цель и мощность
        setTargetPosition(targetTicks, targetTicks, -targetTicks, -targetTicks);
        setModeRunToPosition();
        setPower(0.5, 0.5, 0.5, 0.5);

        // Ждем, пока робот не доедет
        while (opModeIsActive() && isMotorsBusy()) {
            telemetry.addData("Поворот", "Выполняется...");
            telemetry.update();
        }

        // Останавливаем моторы
        setPower(0, 0, 0, 0);
        setModeRunWithoutEncoder();
    }

    // Метод движения вперед на расстояние (в дюймах)
    private void driveForward(double inches) {
        resetEncoders();

        // Рассчитываем тики. Обычно 1 дюйм = около 50-60 тиков (зависит от колес!)
        int ticksPerInch = 53; // <-- ПОДСТРОЙ ЭТО ЧИСЛО ПОД СВОЕГО РОБОТА
        int targetTicks = (int)(ticksPerInch * inches);

        setTargetPosition(targetTicks, targetTicks, targetTicks, targetTicks);
        setModeRunToPosition();
        setPower(0.7, 0.7, 0.7, 0.7);

        while (opModeIsActive() && isMotorsBusy()) {
            telemetry.addData("Движение", "Выполняется... " + inches + " дюймов");
            telemetry.update();
        }

        setPower(0, 0, 0, 0);
        setModeRunWithoutEncoder();
    }

    // === Вспомогательные методы для работы с энкодерами ===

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
        return leftFrontMotor.isBusy() && rightFrontMotor.isBusy()
                && leftBackMotor.isBusy() && rightBackMotor.isBusy();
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
                telemetry.addData("Шаг", "5: Поворот и движение");
                telemetry.update();

                turnDegrees(90);
                driveForward(65);

                step = 6;
                timer.reset();
            }
        }

        else if (step == 6) {
            // возвращаемся
        }

        else if (step == 7) {
            // включаем пушку
            servoPushka.setPosition(servoPushkaPosition);
            motorPushka.setPower(motorPushkaPower);
            servoTunnel.setPower(1.0);

            if (timer.seconds() >= 2.0) {  // пушка стреляет 2 секунды
                step = 8;
                timer.reset();
        }

        else if (step == 8) {
            leftFrontMotor.setPower(0);
            leftBackMotor.setPower(0);
            rightBackMotor.setPower(0);
            rightFrontMotor.setPower(0);
            motorPushka.setPower(0);
            motorTunnel.setPower(0);
            servoTunnel.setPower(0);
            servoPushka.setPosition(0.0);

        }









        }
    }
}
