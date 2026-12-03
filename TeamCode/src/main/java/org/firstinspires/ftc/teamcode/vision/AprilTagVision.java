package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.Collections;
import java.util.List;

/**
 * 摄像头的 AprilTag 识别接口。建议在 OpMode 的 INIT 阶段创建，结束时调用 close()。
 * ftcPose 是目标相对摄像头的位姿，距离单位为英寸，角度单位为度。
 */
public final class AprilTagVision implements AutoCloseable {
    public static final String DEFAULT_WEBCAM_NAME = "Webcam 1";

    private final AprilTagProcessor processor;
    private final VisionPortal portal;

    public AprilTagVision(HardwareMap hardwareMap) {
        this(hardwareMap, DEFAULT_WEBCAM_NAME);
    }

    public AprilTagVision(HardwareMap hardwareMap, String webcamName) {
        this(hardwareMap, webcamName, AprilTagGameDatabase.getCurrentGameTagLibrary());
    }

    /** 使用自定义标签库，例如为自印标签登记 ID 和实际尺寸以读取 ftcPose。 */
    public AprilTagVision(HardwareMap hardwareMap, String webcamName, AprilTagLibrary tagLibrary) {
        WebcamName webcam = hardwareMap.get(WebcamName.class, webcamName);
        processor = new AprilTagProcessor.Builder()
                .setTagLibrary(tagLibrary)
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();
        portal = VisionPortal.easyCreateWithDefaults(webcam, processor);
    }

    public VisionPortal.CameraState getCameraState() {
        return portal.getCameraState();
    }

    /**
     * 返回最近处理的一帧中的单张标签和标签组。摄像头未在串流时返回空列表。
     * 相机帧率和 OpMode 循环频率不同，连续调用可能读到同一帧。
     */
    public List<AprilTagDetection> getDetections() {
        if (getCameraState() != VisionPortal.CameraState.STREAMING) {
            return Collections.emptyList();
        }
        return Collections.unmodifiableList(processor.getDetections());
    }

    /**
     * 按 ID 查询单张标签。没有找到时返回 null。
     * 未登记尺寸的标签也能返回 ID，此时 ftcPose 为 null。
     */
    public AprilTagSingleDetection findTag(int id) {
        for (AprilTagDetection detection : getDetections()) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;
                if (tag.id == id) {
                    return tag;
                }
            }
        }
        return null;
    }

    /** 按名称或简称查询标签组，使用标签库中的大小写。没有找到时返回 null。 */
    public AprilTagClusterDetection findCluster(String name) {
        if (name == null) {
            return null;
        }
        for (AprilTagDetection detection : getDetections()) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                if (name.equals(cluster.metadata.name) || name.equals(cluster.metadata.shortName)) {
                    return cluster;
                }
            }
        }
        return null;
    }

    @Override
    public void close() {
        portal.close();
    }
}
