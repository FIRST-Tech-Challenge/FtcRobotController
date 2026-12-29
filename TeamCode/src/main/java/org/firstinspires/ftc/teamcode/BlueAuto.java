package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class BlueAuto extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(78.8342, 133.4394, 270);
    private final Pose path1 = poseFactory.of(129.2946, 94.2387, 0);
    private final Pose path1Control1 = poseFactory.of(83.4254, 103.7753, 0);
    private final Pose point2Start = poseFactory.of(129.2946, 94.2387, 0);
    private final Pose point2 = poseFactory.of(79.0229, 8.2091, 90);
    private final Pose point2Control1 = poseFactory.of(92.9992, 97.5306, 0);
    private final Pose point2Control2 = poseFactory.of(141.5, 0.468, 0);
    private final Pose point2Control3 = poseFactory.of(81.4469, 42.4675, 0);
    private final Pose point3Start = poseFactory.of(79.0229, 8.2091, 90);
    private final Pose point3 = poseFactory.of(95.0619, 25.335, 270);
    private final Pose point3Control1 = poseFactory.of(79.9359, 40.1571, 0);
    private final Pose point4Start = poseFactory.of(95.0619, 25.335, 270);
    private final Pose point4 = poseFactory.of(95.0092, 11.7283, 270);
    private final Pose point5Start = poseFactory.of(95.0092, 11.7283, 270);
    private final Pose point5 = poseFactory.of(79.1072, 8.5885, 90);
    private final Pose point5Control1 = poseFactory.of(83.0104, 71.4023, 0);
    private final Pose point6Start = poseFactory.of(79.1072, 8.5885, 90);
    private final Pose point6 = poseFactory.of(131.1756, 46.0724, 90);
    private final Pose point6Control1 = poseFactory.of(73.7447, 38.219, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2Control2, point2Control3, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.curve(point6Start, point6Control1, point6).linear(point6Start, point6);
    }
}
