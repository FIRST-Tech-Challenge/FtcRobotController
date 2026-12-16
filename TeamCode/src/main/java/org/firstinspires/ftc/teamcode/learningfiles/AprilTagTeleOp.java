package org.firstinspires.ftc.teamcode.learningfiles;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@TeleOp(name = "AprilTag Coordinates", group = "Testing")
public class AprilTagTeleOp extends LinearOpMode {

    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    @Override
    public void runOpMode() {
        // 1. Инициализация процессора AprilTag
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(true)          // Рисовать оси координат на превью
                .setDrawCubeProjection(true) // Рисовать 3D куб проекции
                .build();

        // 2. Настройка камеры и VisionPortal
        try {
            // ВАЖНО: Замените "Webcam 1" на точное имя вашей камеры из Hardware Config!
            // Если вы используете веб-камеру USB, убедитесь, что она подключена и названа правильно.
            WebcamName webcam = hardwareMap.get(WebcamName.class, "Webcam 1");

            visionPortal = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .addProcessor(aprilTag)
                    .build();

            // Видеопоток включается автоматически при создании VisionPortal
            // Нет необходимости вызывать setStreamEnabled

        } catch (Exception e) {
            telemetry.addData("Error", "Failed to init camera: " + e.getMessage());
            telemetry.update();
            return;
        }

        telemetry.addData("Status", "Waiting for start...");
        telemetry.addData("Hint", "Check DS Camera Stream");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            try {
                List<AprilTagDetection> detections = aprilTag.getDetections();
                boolean tagFound = false;

                for (AprilTagDetection detection : detections) {
                    if (detection instanceof org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection) {

                        FieldCoordinateTransformer.RobotPoseGlobal robotPos =
                                FieldCoordinateTransformer.calculateRobotPosition(detection);

                        if (robotPos != null) {
                            int id = ((org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection) detection).id;

                            telemetry.addData("TAG ID", "%d", id);
                            telemetry.addData("ROBOT X (m)", "%.3f", robotPos.x);
                            telemetry.addData("ROBOT Y (m)", "%.3f", robotPos.y);
                            telemetry.addData("HEADING (deg)", "%.1f", robotPos.heading);

                            double dist = Math.hypot(detection.ftcPose.x, detection.ftcPose.y);
                            telemetry.addData("DIST TO TAG (m)", "%.3f", dist);

                            tagFound = true;
                        }
                    }
                }

                if (!tagFound) {
                    telemetry.addData("Status", "No known tags detected");
                }

            } catch (Exception e) {
                telemetry.addData("Error", "Loop error: " + e.getMessage());
                e.printStackTrace();
            }

            telemetry.update();
            sleep(20);
        }

        // Освобождаем ресурсы
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}