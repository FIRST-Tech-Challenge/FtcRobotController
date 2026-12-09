package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.gamepad1;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.geometry.BezierLine;
public class autofireTest {

    /*
    So just
    - Determine which quadrant we are in
    - Then just turn to the position of the bucket (Likely need to set color (red/blue) ahead of time)
    - Then determine distance from our position to the bucket
    - Using that, find power to run launch motor at
    - Fire
    */

    public enum Color {
        RED,
        BLUE
    }

    // Pedro path has 0,0 as the bottom left, 144,144 at top right
    private final Follower follower;

    // Config vars:
    // **COORDINATES NOT CHECKED**
    private final double[] lowerBlueCoords = {
            84.75,
            56.56
    };
    private final double[] upperBlueCoords = {
            84.75,
            87.44
    };
    private final double[] lowerRedCoords = {
            59.25,
            56.56
    };
    private final double[] upperRedCoords = {
            59.25,
            87.44
    };

    private final int bluePowerArchived = 3500; // This was marked with @disabled no clue if we're using it. Will use other
    private final int bluePower = 3300; //blueAutoWith14607
    private final int redPower = 3280;

    // Launch spot limits (see notes in launchBall)
    private final double idealLaunchDistance = 37.86; // inches from goal
    private final double launchDistanceTolerance = 2.0; // inches either side of ideal **NOT TESTED**
    private final double maxLaunchAngle = 124.7; // degrees; robot->goal direction must be within [-124.7, 124.7]

    public autofireTest(Follower follower) {
        this.follower = follower;
    }

    private void aimAtCoord(double[] coordinate, Pose currentPose) {
        // Heading (radians) from the robot to the goal:
        // atan(goalY - robotY, goalX - robotX)
        double targetX = coordinate[0];
        double targetY = coordinate[1];

        double targetHeading = Math.atan2(targetY - currentPose.getY(),
                targetX - currentPose.getX());

        // Rotate to targetHeading while keeping the current x, y
        follower.holdPoint(new Pose(currentPose.getX(), currentPose.getY(), targetHeading));
    }
    private void calculatePower(double[] goalCoordinate, double[] currentCoordinate) {
        double goalX = goalCoordinate[0];
        double goalY = goalCoordinate[1];
        double robotX = currentCoordinate[0];
        double robotY = currentCoordinate[1];

        // Use Pythagorean theorem to find distance
        double distance = Math.sqrt(Math.pow(robotX - goalX, 2) + Math.pow(robotY - goalY, 2));

        // Add code that does distance to power calc here:

    }

    // Same top/bottom half logic as fireSequence
    private double[] getGoalCoords(Color color, Pose pose) {
        if (pose.getY() >= 72) {
            return color == Color.RED ? upperRedCoords : upperBlueCoords;
        } else {
            return color == Color.RED ? lowerRedCoords : lowerBlueCoords;
        }
    }
    private int getGoalPowerSetting(Color color) {
        // This function is pretty similar to getGoalCoords except it returns the power setting
        // Also it doesn't care what the pose is
        return color == Color.Red ? redPower : bluePower;
    }
    // Returns true if we're on the "curve" around the goal (right distance) and not at a forbidden angle
    private boolean canLaunch(Color color, Pose pose) {
        double[] goal = getGoalCoords(color, pose);

        double dx = goal[0] - pose.getX();
        double dy = goal[1] - pose.getY();

        // Distance check: must be close to the ideal distance
        double distance = Math.hypot(dx, dy);
        if (Math.abs(distance - idealLaunchDistance) > launchDistanceTolerance) {
            return false;
        }

        // Angle check: direction from robot to goal, in degrees from -180 to 180
        // 124.7 through 235.3 (i.e. beyond +/-124.7) is forbidden
        double angleToGoal = Math.toDegrees(Math.atan2(dy, dx));
        return wha.abs(angleToGoal) <= maxLaunchAngle;
    }
    private void moveToFiringPosition(Color color, Pose pose) {
        // In the auto mode, we fire from 37.85 and 37.87 inches
        // Direction to goalCoords = 124.7 relative to goalCoords
        // Heading set = 123 degrees

        // So, we know 37.86 (average of the two distances) is the ideal distance to shoot from, based on our RPMs defined above
        // So there is a curve around the goalCoords that we can shoot from
        // Every point on the curve is same distance from goalCoords
        // So, we just need to either back up or reverse until we get to a spot on that curve
        // We are already angled correctly

        //But we also need to be carful because if we shoot at an angle too great, it'll hit the sides of the goalCoords
        // This is just something that needs to be tested in person, but we know that 124.7 is valid
        // So I'm just going to say 235.3 (360-124.7) through 124.7 is only what we allow
        // 124.7 through 235.3 is forbidden

        // Oh, it should be noted this is NOT the most ideal solution
        // The most ideal solution is to use calculatePower() which would control the velocity of the flywheel so we can shoot from ANY distance
        // BUT we don't have a formula yet to convert distance to velocity.
        // We need to record the velocity that works from a bunch of different distances to find this
        // Unknown if we'll have time for that before next competition
        // Then again, the robot is pretty fast, so the difference is likely not *that* big

        // Now for the execution: We are already facing the correct way, so the question is just: Is the curve in front of us, or behind us? If so, how far do we need to move to get to it?

        double[] goalCoords = getGoalCoords(color, pose);
        double dx = goalCoords[0] - pose.getX();
        double dy = goalCoords[1] - pose.getY();

        double distanceToGoal = Math.hypot(dx, dy);

        double ux = dx / distanceToGoal;
        double uy = dy / distanceToGoal;
        double heading = Math.atan2(dy, dx); // keep facing the goalCoords

        double targetX = goalCoords[0] - ux * idealLaunchDistance;
        double targetY = goalCoords[1] - uy * idealLaunchDistance;

        Pose target = new Pose(targetX, targetY, heading);
        follower.followPath(
                follower.pathBuilder()
                        .addPath(new BezierLine(pose, target))
                        .setConstantHeadingInterpolation(heading)
                        .build()
        );
    }
    private void launchBall(Color color, int power) {
        spinner = hardwareMap.get(DcMotorEx.class, "spinner");
        spinner.setDirection(DcMotor.Direction.REVERSE);
        spinner.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        spinner.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(18, 0, 0, 14));

        // Now if we were cool people we'd be dynamically calculating power as I ranted about in moveToFiringPosition()
        // But we're not
        // So it's all statically set
        // ......

        spinner.setVelocity(power / 60.0 * 28); // Just grabbed this straight from auto

        // Stop
        spinner.setVelocity(0);


    }
    void fireSequence(Color color) {
        follower.update();
        Pose currentPose = follower.getPose();

        double y = currentPose.getY(); // Y position in inches
        if (y >= 72) { // Top half (y = 0 is the bottom)
            if (color == Color.RED) {
                aimAtCoord(upperRedCoords, currentPose);
                if (canLaunch(color, pose)) {
                    telemetry.addData("Can't launch");
                    moveToFiringPosition(color, pose);
                    launchBall(getGoalPowerSetting(color););
                }
                else {
                    // If we can't launch, vibrate the controller.
                    gamepad1.rumble(200);
                }
            } else {
                if (canLaunch(color, pose)) {
                    telemetry.addData("Can't launch");
                    moveToFiringPosition(color, pose);
                    launchBall(getGoalPowerSetting(color););
                }
                else {
                    // If we can't launch, vibrate the controller.
                    gamepad1.rumble(200);
                }
            }
        } else { // Bottom half
            if (color == Color.RED) {
                aimAtCoord(lowerRedCoords, currentPose);
                if (canLaunch(color, pose)) {
                    telemetry.addData("Can't launch");
                    moveToFiringPosition(color, pose);
                    launchBall(getGoalPowerSetting(color););
                }
                else {
                    // If we can't launch, vibrate the controller.
                    gamepad1.rumble(200);
                }
            } else {
                if (canLaunch(color, pose)) {
                    telemetry.addData("Can't launch");
                    moveToFiringPosition(color, pose);
                    launchBall(getGoalPowerSetting(color););
                }
                else {
                    // If we can't launch, vibrate the controller.
                    gamepad1.rumble(200);
                }
            }
        }
    }
}