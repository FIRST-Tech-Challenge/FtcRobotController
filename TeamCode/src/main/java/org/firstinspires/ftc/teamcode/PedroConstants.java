package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/**
 * Configuration constants for Pedro Pathing.
 */
public class PedroConstants {
    // Hardware Motor Names
    public static final String LEFT_FRONT = "driveFL";
    public static final String LEFT_REAR  = "driveBL";
    public static final String RIGHT_FRONT = "driveFR";
    public static final String RIGHT_REAR  = "driveBR";

    // Odometry Encoder Names
    public static final String PARALLEL_POD   = "par0";  // Drives parallel to forward movement
    public static final String PERP_POD       = "perp0"; // Drives perpendicular (lateral)
    public static final String IMU_NAME       = "imu";

    // Default Field Starting Pose: Pose(X, Y, Heading in Radians)
    public static final Pose START_POSE = new Pose(0, 0, Math.toRadians(0));
}