package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.pedropathing.paths.Path;
import com.pedropathing.api.Paths;

@Autonomous(name = "baseAuto", group = "Linear OpMode")
public class baseAuto extends LinearOpMode {
    public boolean side;
    private Follower follower;
    public Intake intake;          // Use your Intake class here
    public shooter19376 shooter;
    Pose goalPose;

    public enum RobotState {
        IDLE,
        INTAKE,
        SHOOT,
        FAR_SHOOT
    }

    public RobotState robotState = RobotState.IDLE;

    @Override
    public void runOpMode() {

        // 1. Initialize hardware and follower tracking
        follower = Constants19376.createFollower(hardwareMap);

        // Setup initial position safely using an explicit local variable
        Pose startPose;
        if (PoseStorage.currentPose != null) {
            startPose = PoseStorage.currentPose;
        } else {
            // Default position if PoseStorage is empty
            startPose = new Pose(10, 10, Math.toRadians(0));
        }

        follower.setPose(startPose);
        follower.update();

        // Initialize your Intake and Shooter classes
        intake = new Intake(hardwareMap);
        shooter = new shooter19376(hardwareMap);
        goalPose = new Pose(55, 63, 0);

        waitForStart();

        Pose targetPose = new Pose(72, 5, Math.toRadians(0));

        // 2. Queue movement path with explicit start and target poses + linear heading interpolation
        follower.follow(
                Paths.line(startPose, targetPose)
                        .linear(startPose, targetPose)
        );

        // Brief sleep to let the follower initialize its movement state
        sleep(100);

        // 3. Main execution loop
        while (opModeIsActive() && !isStopRequested()) {

            follower.update();
            shooter.update();

            // Turn the intake on using your Intake class state
            intake.setIntakeState(Intake.IntakeState.ON);

            Pose currentPose = follower.pose();

            // Turret calculations will run continuously while the robot is driving
            if (currentPose != null) {
                double[] shooterSettings = shooter.SOTMTurretAngle(
                        currentPose, goalPose, new Vector(0, 0));
                shooter.setTurretAngle(shooterSettings[0]);
                shooter.setShooterVelocity(shooterSettings[1]);
            }

            // Telemetry updates
            if (currentPose != null) {
                telemetry.addData("State", robotState);
                telemetry.addData("Robot Moving", follower.isBusy());
                telemetry.addData("robot pos x", currentPose.x());
                telemetry.addData("robot pos y", currentPose.y());
                telemetry.addData("robot pos h", Math.toDegrees(currentPose.heading()));
            }
            telemetry.update();
        }
    }
}