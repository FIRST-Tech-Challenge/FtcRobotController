package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.vision.AprilTagVision;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

/** 在 Driver Station 上查看 AprilTag 识别结果。 */
@TeleOp(name = "Test: AprilTag", group = "Calibration")
public class AprilTagTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        try (AprilTagVision vision = new AprilTagVision(hardwareMap)) {
            while (opModeInInit() || opModeIsActive()) {
                List<AprilTagDetection> detections = vision.getDetections();
                telemetry.addData("Camera", vision.getCameraState());
                telemetry.addData("Targets", detections.size());

                for (AprilTagDetection detection : detections) {
                    if (detection instanceof AprilTagSingleDetection) {
                        AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;
                        String name = tag.metadata == null ? "Unlisted tag" : tag.metadata.name;
                        telemetry.addData("Tag " + tag.id, name);
                    } else if (detection instanceof AprilTagClusterDetection) {
                        AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                        telemetry.addData("Cluster " + cluster.metadata.shortName, "%s (%d%%)",
                                cluster.metadata.name, cluster.percentClusterFound);
                    }

                    AprilTagPoseFtc pose = detection.ftcPose;
                    if (pose != null) {
                        telemetry.addData("Range / bearing / yaw", "%.1f in / %.1f deg / %.1f deg",
                                pose.range, pose.bearing, pose.yaw);
                    }
                }

                telemetry.update();
                sleep(50);
            }
        }
    }
}
