package org.firstinspires.ftc.teamcode.Modules;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class DriveV2 {
    private Follower follower;
    private boolean lastOptionsButton = false;

    public DriveV2(HardwareMap hardwareMap) {
        follower = Constants.create(hardwareMap);
    }

    public void setStartPose() {
        follower.setPose(OpModeStorage.autonomousEndPose);
        follower.update();
    }

    public void update(Gamepad gamepad) {
        boolean currentOptionsButton = gamepad.options;
        if (currentOptionsButton && !lastOptionsButton) {
            Pose resetPose = new Pose(follower.pose().x(), follower.pose().y(), 0.0);
            follower.setPose(resetPose);
        }
        lastOptionsButton = currentOptionsButton;

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad.left_stick_y,
                -gamepad.left_stick_x,
                -gamepad.right_stick_x,
                follower.pose().heading()
        );
        follower.manual(powers);
        follower.update();
    }
    public Pose getPose() {
        return follower.pose();
    }
    public void sendTelemetry(Telemetry telemetry) {
        telemetry.addData("Current Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Start X", OpModeStorage.autonomousEndPose.x());
        telemetry.addData("Start Y", OpModeStorage.autonomousEndPose.y());
        telemetry.addData("Start Heading (deg)", Math.toDegrees(OpModeStorage.autonomousEndPose.heading()));
    }
}
