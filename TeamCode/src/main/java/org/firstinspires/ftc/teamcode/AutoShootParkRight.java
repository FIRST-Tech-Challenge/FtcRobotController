package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * RIGHT version of the autonomous (added 2026-12-16).
 * All the steps and settings are in AutoShootAndPark.java. This file only says which way to turn
 * after shooting, so the drivers don't have to touch the gamepad.
 */
@Autonomous(name = "Auto RIGHT: Shoot + Park", group = "StarterBot",
        preselectTeleOp = "Mec BioBuzz StarterBot Teleop")
public class AutoShootParkRight extends AutoShootAndPark {
    @Override
    protected boolean turnsLeft() {
        return false;
    }
}
