package org.firstinspires.ftc.teamcode;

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
import org.firstinspires.ftc.teamcode.RoadRunner.PinpointLocalizer;


import java.util.List;

public class AprilTagLocator {

    private final HardwareMap hardwareMap;
    private final Telemetry telemetry;
    private AprilTagProcessor aprilTagProcessor;
    private VisionPortal visionPortal;
    private String cameraName = "Webcam 1";
    private final FieldState fieldState;

    // Параметры камеры
    private final double camOffsetX;
    private final double camOffsetY;
    private final double camHeight;
    private final double camPitch;

    public AprilTagLocator(HardwareMap hardwareMap, Telemetry telemetry,
                           FieldState fieldState,
                           double camOffsetX, double camOffsetY, double camHeight, double camPitch) {
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;
        this.fieldState = fieldState;
        this.camOffsetX = camOffsetX;
        this.camOffsetY = camOffsetY;
        this.camHeight = camHeight;
        this.camPitch = camPitch;
    }

    public void initCamera() {
        // Собираем библиотеку: стандартные 36h11 + наши ID 30-45
        AprilTagLibrary.Builder libBuilder = new AprilTagLibrary.Builder();
        for (int id = 30; id <= 45; id++) {
            // 2.0 и 2.0 — ширина и высота тега в дюймах (стандарт FTC)
            libBuilder.addTag(id, "Tag " + id, 2.0, DistanceUnit.INCH);
        }
        AprilTagLibrary library = libBuilder.build();

        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setTagLibrary(library)   // ← ключевая строка
                .build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, cameraName))
                .addProcessor(aprilTagProcessor)
                .build();
    }

    /**
     * Найти начальную позу по первому попавшемуся тегу
     */
    @SuppressWarnings("BusyWait")
    public Pose2d findInitialPose() {
        if (visionPortal == null) initCamera();

        telemetry.addLine("Наведите камеру на любой тег...");
        telemetry.update();

        AprilTagSingleDetection targetDetection = null;
        long startTime = System.currentTimeMillis();

        while (targetDetection == null && System.currentTimeMillis() - startTime < 10000) {
            List<AprilTagDetection> detections = aprilTagProcessor.getDetections();
            for (AprilTagDetection detection : detections) {
                if (detection instanceof AprilTagSingleDetection) {
                    AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                    if (fieldState.hasTag(single.id) && single.ftcPose != null) {
                        targetDetection = single;
                        break;
                    }
                }
            }
            telemetry.addLine("Поиск любого тега...");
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
     * Попытаться найти тег один раз (не блокирует).
     * Возвращает позу, если тег виден, или null, если нет.
     */
    public Pose2d tryFindInitialPose() {
        if (visionPortal == null) initCamera();

        List<AprilTagDetection> detections = aprilTagProcessor.getDetections();
        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                if (fieldState.hasTag(single.id) && single.ftcPose != null) {
                    Pose2d pose = calculateRobotPose(single);
                    if (pose != null) {
                        telemetry.addData("Тег найден сразу", "ID %d", single.id);
                        telemetry.addData("Начальная поза", "X: %.2f, Y: %.2f, H: %.1f°",
                                pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()));
                        telemetry.update();
                        return pose;
                    }
                }
            }
        }

        telemetry.addLine("Тег не виден — старт с (0,0,0)");
        telemetry.update();
        return null;
    }

    /**
     * Получить коррекцию позы с автоматическим определением высоты тега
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

        if (validSamples == 0) return null;

        double avgX = sumX / validSamples;
        double avgY = sumY / validSamples;
        double avgHeading = Math.atan2(sumSin / validSamples, sumCos / validSamples);

        return new Pose2d(avgX, avgY, avgHeading);
    }

    /**
     * Вычислить позу робота с автоматическим определением высоты тега
     */
    private Pose2d calculateRobotPose(AprilTagSingleDetection detection) {
        // Вычисляем высоту тега над полом
        double tagHeight = calculateTagHeight(detection);

        // Получаем координаты тега в зависимости от его высоты
        FieldState.TagLocation tagLoc = fieldState.getTagByHeight(detection.id, tagHeight);
        if (tagLoc == null) return null;

        double relX = detection.ftcPose.x;
        double relZ = detection.ftcPose.z;
        double relYawRad = Math.toRadians(detection.ftcPose.yaw);

        // Корректировка дистанции с учётом наклона камеры
        double pitchRad = Math.toRadians(camPitch);
        double correctedRelZ = relZ * Math.cos(pitchRad) - camHeight * Math.sin(pitchRad);

        // Глобальный угол робота
        double robotHeading = tagLoc.heading - relYawRad + Math.PI;
        robotHeading = normalizeAngle(robotHeading);

        // Глобальные координаты камеры
        double camX = tagLoc.x - (correctedRelZ * Math.cos(robotHeading) - relX * Math.sin(robotHeading));
        double camY = tagLoc.y - (correctedRelZ * Math.sin(robotHeading) + relX * Math.cos(robotHeading));

        // Пересчёт камеры -> центр робота
        double globalOffX = camOffsetX * Math.cos(robotHeading) - camOffsetY * Math.sin(robotHeading);
        double globalOffY = camOffsetX * Math.sin(robotHeading) + camOffsetY * Math.cos(robotHeading);

        double robotX = camX - globalOffX;
        double robotY = camY - globalOffY;

        // Отладочная телеметрия
        telemetry.addData("Тег ID", "%d (высота: %.1f\")", detection.id, tagHeight);

        return new Pose2d(robotX, robotY, robotHeading);
    }

    /**
     * Вычислить высоту тега над полом по данным камеры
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