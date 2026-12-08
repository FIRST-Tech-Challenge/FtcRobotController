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

    private final double blueAuto = 3500; // This was marked with @disabled no clue if we're using it. Will use other
    private final double blueAutoWith14607 = 3300;
    private final double redAuto = 3280;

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
        goalX = goalCoordinate[0];
        goalY = goalCoordinate[1];
        robotX = currentCoordinate[0];
        robotY = currentCoordinate[1];

        // Use Pythagorean theorem to find distance
        double distance = Math.sqrt(math.pow(robotX-goalX, 2) + math.pow(robotY-goalY, 2));

        // Add code that does distance to power calc here:

    }
    private void launchBall(Color color, Pose pose) {
        // In the auto mode, we fire from 37.85 and 37.87 inches
        // Direction to goal = 124.7 relative to goal
        // Heading set = 123 degrees

        // So, we know 37.86 (average of the two distances) is the ideal distance to shoot from, based on our RPMs defined above
        // So there is a curve around the goal that we can shoot from
        // Every point on the curve is same distance from goal
        // So, we just need to either back up or reverse until we get to a spot on that curve
        // We are already angled correctly

        //But we also need to be carful because if we shoot at an angle too great, it'll hit the sides of the goal
        // This is just something that needs to be tested in person, but we know that 124.7 is valid
        // So I'm just going to say 235.3 (360-124.7) through 124.7 is only what we allow
        // 124.7 through 235.3 is forbidden

        // Oh, it should be noted this is NOT the most ideal solution
        // The most ideal solution is to use calculatePower() which would control the velocity of the flywheel so we can shoot from ANY distance
        // BUT we don't have a formula yet to convert distance to velocity.
        // We need to record the velocity that works from a bunch of different distances to find this
        // Unknown if we'll have time for that before next competition
        // Then again, the robot is pretty fast, so the difference is likely not *that* big
    }
    void fireSequence(Color color) {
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