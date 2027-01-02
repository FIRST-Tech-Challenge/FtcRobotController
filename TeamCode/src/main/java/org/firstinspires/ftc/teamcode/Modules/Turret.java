
package org.firstinspires.ftc.teamcode.Modules;

import static org.firstinspires.ftc.teamcode.Modules.RobotConfig.*;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class Turret {

    private ServoImplEx turretServo;

    public Turret(HardwareMap hardwareMap) {

        turretServo = hardwareMap.get(
                ServoImplEx.class,
                "turretServo"
        );

        turretServo.setPwmRange(
                new PwmControl.PwmRange(500, 2500)
        );
    }

    // Convert desired turret angle to servo position
    public void setAngle(double angleDeg) {

        double servoAngle = angleDeg / TURRET_GEAR_RATIO;

        double position = TURRET_CENTER_POS
                - (servoAngle / TURRET_SERVO_RANGE_DEG);

        turretServo.setPosition(
                Range.clip(
                        position,
                        TURRET_MIN_POS,
                        TURRET_MAX_POS
                )
        );
    }

    // Automatically aim toward the goal
    public void aimAtGoal(Pose robotPose) {

        double heading = robotPose.heading();

        // Calculate physical turret position
        double turretX = robotPose.x()
                + TURRET_OFFSET_X * Math.cos(heading)
                - TURRET_OFFSET_Y * Math.sin(heading);

        double turretY = robotPose.y()
                + TURRET_OFFSET_X * Math.sin(heading)
                + TURRET_OFFSET_Y * Math.cos(heading);

        double targetX;
        double targetY;

        if (robotPose.y() < FIELD_CENTER_Y) {
            targetX = HIVE_1_X;
            targetY = HIVE_1_Y;
        } else {
            targetX = HIVE_2_X;
            targetY = HIVE_2_Y;
        }

        double dx = targetX - turretX;
        double dy = targetY - turretY;

        double targetHeading = Math.atan2(dy, dx);

        // Convert field heading to robot-relative angle
        double relativeAngle = AngleUnit.normalizeRadians(
                targetHeading - robotPose.heading()
        );

        // Command turret
        setAngle(Math.toDegrees(relativeAngle));
    }

    // Get last commanded servo position
    public double getPosition() {
        return turretServo.getPosition();
    }
}
