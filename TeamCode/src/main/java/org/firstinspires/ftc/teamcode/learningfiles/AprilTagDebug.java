package org.firstinspires.ftc.teamcode.learningfiles;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

@TeleOp(name = "AprilTag Debug", group = "Debug")
public class AprilTagDebug extends OpMode {

    private AprilTagProcessor aprilTagProcessor;
    private VisionPortal visionPortal;

    @Override
    public void init() {
        // Создаём процессор с явной загрузкой библиотеки тегов текущего сезона
        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setDrawAxes(true)           // рисовать оси координат на детекциях
                .setDrawCubeProjection(true) // рисовать куб на тегах
                .setDrawTagOutline(true)     // рисовать контур тега
                .build();

        // Инициализируем камеру
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTagProcessor)
                .build();

        telemetry.addLine("Камера инициализирована. Наведите на любой тег.");
        telemetry.update();
    }

    @Override
    public void loop() {
        List<AprilTagDetection> detections = aprilTagProcessor.getDetections();

        telemetry.addData("Всего детекций", detections.size());
        telemetry.addData("", "");

        if (detections.isEmpty()) {
            telemetry.addLine("Теги не видны!");
            telemetry.addLine("Проверьте:");
            telemetry.addLine("- Освещение");
            telemetry.addLine("- Расстояние (0.5-2 метра)");
            telemetry.addLine("- Камеру направлена на тег");
        } else {
            for (AprilTagDetection detection : detections) {
                if (detection instanceof AprilTagSingleDetection) {
                    AprilTagSingleDetection single = (AprilTagSingleDetection) detection;

                    telemetry.addData("=== Тег ID: %d ===", single.id);

                    if (single.ftcPose != null) {
                        telemetry.addData("  X (влево/вправо)", "%.2f\"", single.ftcPose.x);
                        telemetry.addData("  Y (вверх/вниз)", "%.2f\"", single.ftcPose.y);
                        telemetry.addData("  Z (дистанция)", "%.2f\"", single.ftcPose.z);
                        telemetry.addData("  Yaw", "%.1f°", single.ftcPose.yaw);
                        telemetry.addData("  Pitch", "%.1f°", single.ftcPose.pitch);
                        telemetry.addData("  Roll", "%.1f°", single.ftcPose.roll);
                    } else {
                        telemetry.addData("  ftcPose", "null (нет данных о позе)");
                    }

                    if (single.metadata != null) {
                        telemetry.addData("  Metadata", "есть (ID в библиотеке)");
                        telemetry.addData("  Имя тега", single.metadata.name);
                    } else {
                        telemetry.addData("  Metadata", "null (ID НЕ в библиотеке!)");
                    }

                    telemetry.addData("", "");
                } else {
                    telemetry.addData("Кластерная детекция", "без ID");
                }
            }
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        if (visionPortal != null) visionPortal.close();
    }
}