package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;

public class autofireTest {

    /*
    So just
    - Determine which quadrant we are in
    - Then just turn to the position of the bucket (Likely need to set color (red/blue) ahead of time)
    - Then determine distance from our position to the bucket
    - Using that, find power to run launch motor at
    - Fire
    */

    public enum Color {RED, BLUE}

    // Pedro path has 0,0 as the bottom left, 144,144 at top right
    private final Follower follower;

    // Config vars:
    // **COORDINATES NOT CHECKED**
    private final double[] lowerBlueCoords = {84.75, 56.56};
    private final double[] upperBlueCoords = {84.75, 87.44};
    private final double[] lowerRedCoords = {59.25, 56.56};
    private final double[] upperRedCoords = {59.25, 87.44};

    public autofireTest(Follower follower) {
        this.follower = follower;
    }

    private void aimAtCoord(double[] coordinate, Pose currentPose) {
        // Heading (radians) from the robot to the goal:
        // atan2(goalY - robotY, goalX - robotX)
        double targetX = coordinate[0];
        double targetY = coordinate[1];

        double targetHeading = Math.atan2(targetY - currentPose.getY(),
                targetX - currentPose.getX());

        // Rotate to targetHeading while keeping the current x, y
        follower.holdPoint(new Pose(currentPose.getX(), currentPose.getY(), targetHeading));
    }
    private void calculatePower(double[] goalCoordinate, double[] currentCoordinate) {
        goalX = goalCoordinate[0];
        goalY = goalCoordinate[1];
        robotX = currentCoordinate[0];
        robotY = currentCoordinate[1];

        // Use Pythagorean theorem to find distance
        double distance = Math.sqrt(math.pow(robotX-goalX, 2) + math.pow(robotY-goalY, 2));

        // Add code that does distance to power calc here:

    }
    void fire(Color color) {
        follower.update();
        Pose currentPose = follower.getPose();

        double y = currentPose.getY(); // Y position in inches
        if (y >= 72) { // Top half (y = 0 is the bottom)
            if (color == Color.RED) {
                aimAtCoord(upperRedCoords, currentPose);
            } else {
                aimAtCoord(upperBlueCoords, currentPose);
            }
        } else { // Bottom half
            if (color == Color.RED) {
                aimAtCoord(lowerRedCoords, currentPose);
            } else {
                aimAtCoord(lowerBlueCoords, currentPose);
            }
        }
    }
}