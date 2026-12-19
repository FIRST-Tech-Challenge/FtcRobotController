package org.firstinspires.ftc.teamcode.Code_on_19oe12;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.List;

public class AprilTagLocator {

    private final HardwareMap hardwareMap;
    private final Telemetry telemetry;
    private AprilTagProcessor aprilTagProcessor;
    private VisionPortal visionPortal;
    private final String cameraName = "Webcam 1";
    private final FieldState fieldState;

    // Параметры камеры
    private final double camOffsetX;
    private final double camOffsetY;
    private final double camHeight;
    private final double camPitch;
    private final double HEIGHT_THRESHOLD;  // Порог высоты тега (дюймы)

    // Диапазон ID тегов текущего сезона (ЗОВ ПРИРОДЫ)
    private static final int TAG_ID_MIN = 30;
    private static final int TAG_ID_MAX = 45;
    // Реальный физический размер тега (дюймы) — уточните по регламенту!
    private static final double TAG_SIZE_INCH = 3.25;

    public AprilTagLocator(HardwareMap hardwareMap, Telemetry telemetry,
                           FieldState fieldState,
                           double camOffsetX, double camOffsetY,
                           double camHeight, double camPitch,
                           double HEIGHT_THRESHOLD) {
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;
        this.fieldState = fieldState;
        this.camOffsetX = camOffsetX;
        this.camOffsetY = camOffsetY;
        this.camHeight = camHeight;
        this.camPitch = camPitch;
        this.HEIGHT_THRESHOLD = HEIGHT_THRESHOLD;
    }

    public void initCamera() {
        // Создаём кастомную библиотеку тегов для сезона ЗОВ ПРИРОДЫ (ID 30-45)
        AprilTagLibrary.Builder libBuilder = new AprilTagLibrary.Builder();
        for (int id = 30; id <= 45; id++) {
            // 3.25 — реальный размер тега в дюймах (уточните по регламенту!)
            libBuilder.addTag(id, "Tag " + id, 3.25, DistanceUnit.INCH);
        }
        AprilTagLibrary library = libBuilder.build();

        // Создаём процессор с кастомной библиотекой
        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setTagLibrary(library)  // ← ключевая строка
                .build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, cameraName))
                .addProcessor(aprilTagProcessor)
                .build();
    }

    /**
     * Блокирующий поиск начальной позы (ждёт до 10 секунд).
     * Использует только теги в ВЕРХНЕМ положении.
     */
    @SuppressWarnings("BusyWait")
    public Pose2d findInitialPose() {
        if (visionPortal == null) initCamera();

        telemetry.addLine("Наведите камеру на любой тег (верхнее положение)...");
        telemetry.update();

        AprilTagSingleDetection targetDetection = null;
        long startTime = System.currentTimeMillis();

        while (targetDetection == null && System.currentTimeMillis() - startTime < 10000) {
            List<AprilTagDetection> detections = aprilTagProcessor.getDetections();
            for (AprilTagDetection detection : detections) {
                if (detection instanceof AprilTagSingleDetection) {
                    AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                    if (fieldState.hasTag(single.id) && single.ftcPose != null) {
                        double tagHeight = calculateTagHeight(single);
                        if (tagHeight >= HEIGHT_THRESHOLD) {
                            targetDetection = single;
                            break;
                        }
                    }
                }
            }
            telemetry.addLine("Поиск тега в верхнем положении...");
            telemetry.update();
            try { Thread.sleep(50); } catch (InterruptedException e) { break; }
        }

        if (targetDetection == null) {
            telemetry.addLine("Теги не найдены! Старт с (0,0,0)");
            telemetry.update();
            return new Pose2d(0, 0, 0);
        }

        Pose2d pose = calculateRobotPose(targetDetection);
        if (pose == null) {
            telemetry.addLine("Не удалось рассчитать позу! Старт с (0,0,0)");
            telemetry.update();
            return new Pose2d(0, 0, 0);
        }
        telemetry.addData("Стартовый тег", "ID %d", targetDetection.id);
        telemetry.addData("Начальная поза", "X: %.2f, Y: %.2f, H: %.1f°",
                pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()));
        telemetry.update();
        return pose;
    }

    /**
     * Неблокирующий поиск: проверяет теги ОДИН РАЗ.
     * Возвращает позу, если виден тег в верхнем положении, иначе null.
     */
    public Pose2d tryFindInitialPose() {
        if (visionPortal == null) initCamera();

        List<AprilTagDetection> detections = aprilTagProcessor.getDetections();
        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                if (fieldState.hasTag(single.id) && single.ftcPose != null) {
                    double tagHeight = calculateTagHeight(single);
                    if (tagHeight >= HEIGHT_THRESHOLD) {
                        Pose2d pose = calculateRobotPose(single);
                        if (pose != null) {
                            telemetry.addData("Тег найден сразу", "ID %d", single.id);
                            telemetry.addData("Начальная поза", "X: %.2f, Y: %.2f, H: %.1f°",
                                    pose.position.x, pose.position.y,
                                    Math.toDegrees(pose.heading.toDouble()));
                            telemetry.update();
                            return pose;
                        }
                    }
                }
            }
        }

        telemetry.addLine("Тег в верхнем положении не виден — старт с (0,0,0)");
        telemetry.update();
        return null;
    }

    /**
     * Коррекция по всем видимым тегам (только верхнее положение).
     */
    public Pose2d getCorrectionPose() {
        if (visionPortal == null) return null;

        List<AprilTagDetection> detections = aprilTagProcessor.getDetections();

        double sumX = 0, sumY = 0;
        double sumSin = 0, sumCos = 0;
        int validSamples = 0;

        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                if (fieldState.hasTag(single.id) && single.ftcPose != null) {
                    double tagHeight = calculateTagHeight(single);
                    if (tagHeight >= HEIGHT_THRESHOLD) {
                        Pose2d pose = calculateRobotPose(single);
                        if (pose != null) {
                            sumX += pose.position.x;
                            sumY += pose.position.y;
                            sumSin += Math.sin(pose.heading.toDouble());
                            sumCos += Math.cos(pose.heading.toDouble());
                            validSamples++;
                        }
                    }
                }
            }
        }

        if (validSamples == 0) return null;

        double avgX = sumX / validSamples;
        double avgY = sumY / validSamples;
        double avgHeading = Math.atan2(sumSin / validSamples, sumCos / validSamples);

        return new Pose2d(avgX, avgY, avgHeading);
    }

    /**
     * Вычислить позу робота по одному тегу.
     */
    private Pose2d calculateRobotPose(AprilTagSingleDetection detection) {
        double tagHeight = calculateTagHeight(detection);
        FieldState.TagLocation tagLoc = fieldState.getTagByHeight(detection.id, tagHeight);
        if (tagLoc == null) return null;

        double relX = detection.ftcPose.x;
        double relZ = detection.ftcPose.z;
        double relYawRad = Math.toRadians(detection.ftcPose.yaw);

        double pitchRad = Math.toRadians(camPitch);
        double correctedRelZ = relZ * Math.cos(pitchRad) - camHeight * Math.sin(pitchRad);

        double robotHeading = tagLoc.heading - relYawRad + Math.PI;
        robotHeading = normalizeAngle(robotHeading);

        double camX = tagLoc.x - (correctedRelZ * Math.cos(robotHeading) - relX * Math.sin(robotHeading));
        double camY = tagLoc.y - (correctedRelZ * Math.sin(robotHeading) + relX * Math.cos(robotHeading));

        double globalOffX = camOffsetX * Math.cos(robotHeading) - camOffsetY * Math.sin(robotHeading);
        double globalOffY = camOffsetX * Math.sin(robotHeading) + camOffsetY * Math.cos(robotHeading);

        double robotX = camX - globalOffX;
        double robotY = camY - globalOffY;

        telemetry.addData("Тег ID", "%d (высота: %.1f\")", detection.id, tagHeight);

        return new Pose2d(robotX, robotY, robotHeading);
    }

    /**
     * Высота тега над полом по данным камеры.
     */
    private double calculateTagHeight(AprilTagSingleDetection detection) {
        double pitchRad = Math.toRadians(camPitch);
        return camHeight + detection.ftcPose.y * Math.cos(pitchRad)
                + detection.ftcPose.z * Math.sin(pitchRad);
    }

    private double normalizeAngle(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    public void close() {
        if (visionPortal != null) visionPortal.close();
    }
}