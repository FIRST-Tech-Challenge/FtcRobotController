package org.firstinspires.ftc.teamcode.pedro.procedures;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.RobotBase;
import org.junit.jupiter.api.Test;

/** The tuner's "TeleOp now" numbers come from the robot it runs on, picked the way TeleOp picks them. */
class TunerRobotConfigTest {
    @Test
    void eachRobotGetsItsOwnTeleOpSettings() {
        assertEquals(RobotBase.RobotId.BETABOT, RobotBase.robotIdForConfig("2026-plan-a"));
        assertEquals(RobotBase.RobotId.ALPHABOT, RobotBase.robotIdForConfig("2026 new"));
        assertEquals(RobotBase.RobotId.UNKNOWN, RobotBase.robotIdForConfig("something else"));
        assertSame(Constants.LOCALIZER_CONFIG_BETA, Constants.localizerConfigFor(RobotBase.RobotId.BETABOT));
        assertSame(Constants.LOCALIZER_CONFIG_ALPHA, Constants.localizerConfigFor(RobotBase.RobotId.ALPHABOT));
        assertSame(Constants.LOCALIZER_CONFIG_ALPHA, Constants.localizerConfigFor(RobotBase.RobotId.UNKNOWN));
    }
}
