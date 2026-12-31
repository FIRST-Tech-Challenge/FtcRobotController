
package org.firstinspires.ftc.teamcode.Modules;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class ShooterV3 {

    private final Pollen pollen;

    public ShooterV3(HardwareMap hardwareMap) {
        pollen = new Pollen(hardwareMap);
    }

    public void update(Gamepad gamepad1, Gamepad gamepad2) {

        if (gamepad1.x) {
            pollen.shootPollen();
        } else {
            pollen.stopShooting();
        }

        pollen.update();
    }

    public void stop() {
        pollen.stopFlywheel();
    }
}
