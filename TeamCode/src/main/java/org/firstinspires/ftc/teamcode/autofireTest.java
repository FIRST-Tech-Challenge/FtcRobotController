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

    public enum Color { RED, BLUE }

    // Pedro path has 0,0 as the bottom left, 144,144 at top right
    private final Follower follower;

    // Config vars:
    // **COORDINATES NOT CHECKED**
    private final double[] lowerBlueCoords = {84.75, 56.56};
    private final double[] upperBlueCoords = {84.75, 87.44};
    private final double[] lowerRedCoords  = {59.25, 56.56};
    private final double[] upperRedCoords  = {59.25, 87.44};

    public autofireTest(Follower follower) {
        this.follower = follower;
    }
    private void aimAtCord(cordinate: double[], pose) {
        // Formula to find radian to aim at:
        // atan((robot x coordinate - goal x coordinate) / (robot y coordinate - robot x coordinate))
        targetX = cordinate[0];
        targetY = cordinate[1];

        targetHeading = math.atan((currentPose.getY() - targetY) / (currentPose.getX() - targetX));

        // Rotate to targetHeading while maintaining current x,y
        follower.hold(new Pose(currentPose.x(), currentPose.y(), targetHeading));
    }
    void fire(Color color) {
        follower.update();
        Pose currentPose = follower.getPose();

        double y = currentPose.getY(); // Y position in inches
        if (y >= 72) { // Top half (y = 0 is the bottom)
            if (color == Color.RED) {
                // upper red code
            } else {
                // upper blue code
            }
        } else { // Bottom half
            if (color == Color.RED) {
                // lower red code
            } else {
                // lower blue code
            }
        }
    }
}