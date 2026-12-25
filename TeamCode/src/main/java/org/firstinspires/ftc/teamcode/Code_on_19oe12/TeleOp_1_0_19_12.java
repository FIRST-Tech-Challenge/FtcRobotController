package org.firstinspires.ftc.teamcode.Code_on_19oe12;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.RoadRunner.PinpointLocalizer;


@TeleOp(name="TeleOp_1_0_19_12", group = "TeleOp")
public class TeleOp_1_0_19_12 extends OpMode {

    // Моторы колёс
    private DcMotor leftBackMotor = null;
    private DcMotor rightFrontMotor = null;
    private DcMotor rightBackMotor = null;
    private DcMotor leftFrontMotor = null;

    // Мотор и серва пушки
    private DcMotorEx motorPushka = null;
    boolean bWasPressed = false;
    private boolean motorPushkaIsOn = false;
    private double motorPushkaPower = 1.0;
    // === PID-РЕГУЛЯТОР ОБОРОТОВ ===
    private double targetRPM = 1150.0;      // целевые обороты (меняются dpad)
    private double currentRPM = 0.0;        // измеренные обороты
    private double actualPower = 0.0; // мощность, выдаваемая мотору
    // Компенсация просадки напряжения
    private static final double NOMINAL_VOLTAGE = 12.5;  // напряжение при полном заряде
    private com.qualcomm.robotcore.hardware.VoltageSensor voltageSensor = null;

    // Тиков на оборот вала мотора (для REV HD Hex 435 с редуктором 1:1 = 28,
    // для 5203 = 383.6, для 5202 = 480). УТОЧНИТЕ ПО ДАТАШИТУ ВАШЕГО МОТОРА!
    private static final double TICKS_PER_REV = 560;

    // Коэффициенты PID
    private static final double KP = 0.0003;
    private static final double KI = 0.00001;
    private static final double KD = 0.0001;
    private static final double I_LIMIT = 0.15;   // ограничение интеграла (anti-windup)

    private double integral = 0.0;
    private double lastError = 0.0;
    private long lastTimeNanos = 0;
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

    // Мотор захвата
    private DcMotor motorZaxvat = null;
    private boolean motorZaxvatIsOn = false;
    private int motorZaxvatDirection = 1;
    private boolean xWasPressed = false;

    // Одометрия
    private MecanumDrive drive;

    // AprilTags
        // === APRILTAG ЛОКАЛИЗАЦИЯ ===
    private AprilTagLocator tagLocator;
    private FieldState fieldState;

        // Параметры коррекции
    private static final double CORRECTION_WEIGHT = 0.1;
    private static final int CORRECTION_INTERVAL = 10;
    private int correctionCounter = 0;
    private boolean firstTagDetected = false;  // флаг: была ли первая детекция после старта

        // Параметры камеры (ЗАМЕНИТЕ НА РЕАЛЬНЫЕ ЗАМЕРЫ)
    private static final double CAM_OFFSET_X = 0.0;
    private static final double CAM_OFFSET_Y = 0.0;
    private static final double CAM_HEIGHT = 0.0;
    private static final double CAM_PITCH = 43;
    private static final double HEIGHT_THRESHOLD = 40.0;
    private static final double IN_PER_TICK = 0.001987; //калибровка через pintpointtunner
    private ShootingHintCalculator hintCalculator;

    // === АВТОМАТИЧЕСКАЯ СТРЕЛЬБА ===
    private ShootingProfile shootingProfile;
    private boolean autoShootingMode = false;  // false = ручной, true = по позиции
    private boolean backWasPressed = false;    // для переключения режима
    private double autoPower = 0.0;            // рассчитанная авто-мощность
    private double autoServoPos = 0.5;         // рассчитанный авто-угол сервы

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
        motorPushka = hardwareMap.get(DcMotorEx.class, "motorPushka");
        motorPushka.setDirection(DcMotor.Direction.REVERSE);
        motorPushka.setPower(0);
        motorPushka.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);  // энкодер только для чтения

        servoPushka = hardwareMap.get(Servo.class, "servoPushka");
        servoPushka.setDirection(Servo.Direction.REVERSE);


        // Мотор и серва туннеля
        motorTunnel = hardwareMap.get(DcMotor.class, "motorTunnel");
        motorTunnel.setDirection(DcMotor.Direction.REVERSE);
        motorTunnel.setPower(0);

        servoTunnel = hardwareMap.get(CRServo.class, "servoTunnel");
        servoTunnel.setDirection(CRServo.Direction.REVERSE);
        servoTunnel.setPower(0);

        // Мотор захвата
        motorZaxvat = hardwareMap.get(DcMotor.class, "motorZaxvat");
        motorZaxvat.setDirection(DcMotor.Direction.REVERSE);
        motorZaxvat.setPower(0);

        // Компенсация просадки напряжения
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        // AprilTags

        fieldState = new FieldState("Автоопределение высоты");
        // Формат: addTag(id, lowX, lowY, highX, highY, heading)
        // ЗАМЕНИТЕ НА РЕАЛЬНЫЕ ID И КООРДИНАТЫ ВАШЕГО СЕЗОНА
        fieldState.addTag(30, 0, 0, 13.11, 6.26, Math.toRadians(90));
        fieldState.addTag(31, 0, 0, 13.11, 10, Math.toRadians(90));
        fieldState.addTag(32, 0,   0.0, 13.11,   15.51, Math.toRadians(90));
        fieldState.addTag(33,  0, 0,  13.11, 19.25, Math.toRadians(90));
        fieldState.addTag(34,  0, 0,  -13.11, 19.25, Math.toRadians(90));
        fieldState.addTag(35,  0,   0.0,  -13.11,   15.51, Math.toRadians(90));
        fieldState.addTag(36, 0, 0, -13.11, 10, Math.toRadians(90));
        fieldState.addTag(37, 0, 0, -13.11, 6.26, Math.toRadians(90));
        fieldState.addTag(38, 0,   0, -13.11,   -6.26, Math.toRadians(90));
        fieldState.addTag(39,  0, 0,  -13.11, -10, Math.toRadians(90));
        fieldState.addTag(40,  0, 0,  -13.11, -15.51, Math.toRadians(90));
        fieldState.addTag(41,  0,   0,  -13.11,   19.25, Math.toRadians(90));
        fieldState.addTag(42, 0, 0, 13.11, -19.25, Math.toRadians(90));
        fieldState.addTag(43, 0, 0, 13.11, -15.51, Math.toRadians(90));
        fieldState.addTag(44, 0,   0, 13.11,   -10, Math.toRadians(90));
        fieldState.addTag(45,  0, 0,  13.11, -6.26, Math.toRadians(90));
        fieldState.setHeightThreshold(HEIGHT_THRESHOLD);

        // Инициализация AprilTag локатора
        tagLocator = new AprilTagLocator(hardwareMap, telemetry, fieldState,
                CAM_OFFSET_X, CAM_OFFSET_Y, CAM_HEIGHT, CAM_PITCH, HEIGHT_THRESHOLD);

        hintCalculator = new ShootingHintCalculator();
        shootingProfile = new ShootingProfile();

        // БЛОКИРУЮЩИЙ поиск тега до старта (ждёт до 10 секунд)
        Pose2d initialPose = tagLocator.findInitialPose();
        // findInitialPose() никогда не возвращает null — если тег не найден, возвращает (0,0,0)
        drive = new MecanumDrive(hardwareMap, initialPose,
                new PinpointLocalizer(hardwareMap, IN_PER_TICK, initialPose));

        /*
        // Одометрия
        double startX = 0;                          // X в дюймах
        double startY = 0;                          // Y в дюймах
        double startHeadingRad = Math.toRadians(0); // Угол в радианах

        Pose2d initialPose = new Pose2d(startX, startY, startHeadingRad);
        drive = new MecanumDrive(hardwareMap, initialPose);
        */
    }
    /**
     * Расчёт мощности для поддержания целевых оборотов.
     * Использует встроенный getVelocity() (тики/сек) вместо ручного подсчёта.
     */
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
        // === ПЕРЕКЛЮЧЕНИЕ РЕЖИМА СТРЕЛЬБЫ (кнопка BACK) ===
        if (gamepad1.back && !backWasPressed) {
            autoShootingMode = !autoShootingMode;
            if (autoShootingMode) {
                // При переходе в авто — сбрасываем ручные значения
                motorPushkaPower = 0.5;
                servoPushkaPosition = 2;  // середина
            }
        }
        backWasPressed = gamepad1.back;

        // === МОТОР И СЕРВА ПУШКИ ===
        if (gamepad1.b && !bWasPressed) {
            motorPushkaIsOn = !motorPushkaIsOn;
        }
        bWasPressed = gamepad1.b;

        if (autoShootingMode) {
            // АВТО-РЕЖИМ: мощность и угол по расстоянию до улья
            ShootingHint hint = hintCalculator.calculate(drive.localizer.getPose());
            autoPower = shootingProfile.getPower(hint.distanceToHive);
            autoServoPos = shootingProfile.getServoPosition(hint.distanceToHive);

            if (motorPushkaIsOn) {
                motorPushka.setPower(autoPower);
            } else {
                motorPushka.setPower(0.0);
            }
            servoPushka.setPosition(autoServoPos);
        } else {
            // РУЧНОЙ РЕЖИМ: как раньше
            if (motorPushkaIsOn) {
                motorPushka.setPower(motorPushkaPower);
            } else {
                motorPushka.setPower(0.0);
            }
            if (gamepad1.dpad_right && !dpadRightWasPressed) {
                motorPushkaPower = Math.min(1.0, motorPushkaPower + 0.05);
            }
            dpadRightWasPressed = gamepad1.dpad_right;
            if (gamepad1.dpad_left && !dpadLeftWasPressed) {
                motorPushkaPower = Math.max(0.0, motorPushkaPower - 0.05);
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
        }

        if (gamepad1.left_bumper && !rightBumperWasPressed) {
            servoPushkaPosition = Math.min(4, servoPushkaPosition + 1);
        }
        rightBumperWasPressed = gamepad2.left_bumper;

        if (gamepad1.right_bumper && !leftBumperWasPressed) {
            servoPushkaPosition = Math.max(0, servoPushkaPosition - 1);
        }
        leftBumperWasPressed = gamepad1.right_bumper;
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

        // Мотор захвата
        // Направление меняется при удержании dpad_up (как у туннеля)
        if (gamepad1.dpad_up) {
            motorZaxvatDirection = -1;
        } else {
            motorZaxvatDirection = 1;
        }

        if (gamepad1.x && !xWasPressed) {
            motorZaxvatIsOn = !motorZaxvatIsOn;
        }
        xWasPressed = gamepad1.x;

        if (motorZaxvatIsOn) {
            motorZaxvat.setPower(1.0 * motorZaxvatDirection);
        } else {
            motorZaxvat.setPower(0.0);
        }

        // AprilTags

        correctionCounter++;
        if (correctionCounter >= CORRECTION_INTERVAL) {
            correctionCounter = 0;
            Pose2d cameraPose = tagLocator.getCorrectionPose();
            if (cameraPose != null) {
                if (!firstTagDetected) {
                    // ПЕРВАЯ детекция после старта — принимаем координаты камеры как есть, без усреднения
                    drive.localizer.setPose(cameraPose);
                    firstTagDetected = true;
                    telemetry.addData("Первая детекция", "Принята без усреднения");
                } else {
                    // Последующие детекции — взвешенное усреднение с одометрией
                    drive.updatePoseEstimate();
                    Pose2d odomPose = drive.localizer.getPose();
                    double correctedX = odomPose.position.x * (1 - CORRECTION_WEIGHT)
                            + cameraPose.position.x * CORRECTION_WEIGHT;
                    double correctedY = odomPose.position.y * (1 - CORRECTION_WEIGHT)
                            + cameraPose.position.y * CORRECTION_WEIGHT;
                    double odomSin = Math.sin(odomPose.heading.toDouble());
                    double odomCos = Math.cos(odomPose.heading.toDouble());
                    double camSin  = Math.sin(cameraPose.heading.toDouble());
                    double camCos  = Math.cos(cameraPose.heading.toDouble());
                    double correctedSin = odomSin * (1 - CORRECTION_WEIGHT) + camSin * CORRECTION_WEIGHT;
                    double correctedCos = odomCos * (1 - CORRECTION_WEIGHT) + camCos * CORRECTION_WEIGHT;
                    double correctedHeading = Math.atan2(correctedSin, correctedCos);
                    Pose2d correctedPose = new Pose2d(correctedX, correctedY, correctedHeading);
                    drive.localizer.setPose(correctedPose);
                    telemetry.addData("Коррекция", "Применена (усреднение)");
                }
            } else {
                telemetry.addData("Коррекция", "Теги не видны");
            }
        }

        // Одометрия
        drive.updatePoseEstimate();
        Pose2d currentPose = drive.localizer.getPose();

        // Вывод данных
        telemetry.addData("X (сантиметры)", "%.2f", currentPose.position.x * 2.54);
        telemetry.addData("Y (сантиметры)", "%.2f", currentPose.position.y * 2.54);
        telemetry.addData("Угол (градусы)", "%.1f°", Math.toDegrees(currentPose.heading.toDouble()));
        telemetry.addData("", "");

        // === ПОДСКАЗКА ДЛЯ СТРЕЛЬБЫ ===
        ShootingHint hint = hintCalculator.calculate(currentPose);
        telemetry.addData("Позиция", hint.getStatusText());
        if (!hint.isGood) {
            telemetry.addData("Сдвинуться", hint.getMovementText());
        }

        telemetry.addData("", "");
        telemetry.addData("Режим пушки", autoShootingMode ? "АВТО" : "РУЧНОЙ");
        if (autoShootingMode) {
            telemetry.addData("Расст. до улья", "%.1f\"",
                    hintCalculator.calculate(drive.localizer.getPose()).distanceToHive);
            telemetry.addData("Авто мощность", "%.2f", autoPower);
            telemetry.addData("Авто серва", "%.2f", autoServoPos);
        } else {
            telemetry.addData("Ручная мощность", "%.2f", motorPushkaPower);
            telemetry.addData("Ручная серва", "%.2f", servoPushkaPosition * 0.25);
        }

        telemetry.update();
    }
    private double computePushkaPower() {
        double ticksPerSec = motorPushka.getVelocity();
        currentRPM = ticksPerSec * 60.0 / TICKS_PER_REV;
        double measuredRPM = Math.abs(currentRPM);
        double error = targetRPM - measuredRPM;

        long now = System.nanoTime();
        double dt = (lastTimeNanos == 0) ? 0.02 : (now - lastTimeNanos) / 1e9;
        lastTimeNanos = now;
        dt = Math.max(0.001, Math.min(0.1, dt));

        integral += error * dt;
        if (integral > I_LIMIT) integral = I_LIMIT;
        if (integral < -I_LIMIT) integral = -I_LIMIT;

        double derivative = (error - lastError) / dt;
        lastError = error;

        double feedforward = (targetRPM > 0) ? 0.35 : 0.0;
        double power = feedforward + KP * error + KI * integral + KD * derivative;

        // === КОМПЕНСАЦИЯ ПРОСАДКИ НАПРЯЖЕНИЯ ===
        double batteryVoltage = voltageSensor.getVoltage();
        if (batteryVoltage < 6.0) batteryVoltage = 6.0;  // защита от деления на 0
        double voltageCompensation = NOMINAL_VOLTAGE / batteryVoltage;
        power *= voltageCompensation;

        if (power < 0) power = 0;
        if (power > 1) power = 1;

        return power;
    }
    @Override
    public void stop() {
        if (tagLocator != null) {
            tagLocator.close();
        }
    }
}
