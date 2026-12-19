package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.LauncherConfig;
import org.firstinspires.ftc.teamcode.RobotConstants;

@Autonomous(name = "BlueAudience", group = "Competition")
public class BlueAudience extends AutoBase {

    @Override
    protected void runRoutine() {
        brakeFlower();
        // start the flywheel, then scan for the hive tags while it spins up
        robot.launcher.spinUp();

        brakeFlower();

        if (scanForTip(RobotConstants.TAG_BLUE_AUDIENCE_MIN, RobotConstants.TAG_BLUE_AUDIENCE_MAX,
                LauncherConfig.LONG_SCAN_TIME)) {
            shoot();
        } else {
            robot.launcher.stopFlywheel();
        }

        leaveAndPark();
    }

    private void leaveAndPark() {
        double p = RobotConstants.AUTO_POWER;

        driveInches(24, p);
        turnToDegrees(-90, p);
        driveInches(41, p);
        driveSeconds(0.25, -p);
    }
}
