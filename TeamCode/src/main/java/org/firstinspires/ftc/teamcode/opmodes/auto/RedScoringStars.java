package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.LauncherConfig;
import org.firstinspires.ftc.teamcode.RobotConstants;

@Autonomous(name = "RedScoringStars", group = "Competition")
public class RedScoringStars extends AutoBase {

    @Override
    protected void runRoutine() {
        brakeFlower();
        // start the flywheel, then scan for the hive tags while it spins up
        robot.launcher.spinUp();

        if (scanForTip(RobotConstants.TAG_RED_SCORING_MIN, RobotConstants.TAG_RED_SCORING_MAX,
                LauncherConfig.LONG_SCAN_TIME)) {
            waitSeconds(0.3);
            shoot();
        } else {
            robot.launcher.stopFlywheel();
        }

        leaveAndPark();
    }

    private void leaveAndPark() {
        double p = RobotConstants.AUTO_POWER;

        driveInches(24, p);
        driveSeconds(0.25, -p);
    }
}
