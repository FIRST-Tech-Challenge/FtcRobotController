package org.firstinspires.ftc.teamcode.Modules;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class ShooterV3 {

    private final Pollen pollen;
    private final Nectar nectar;

    public ShooterV3(HardwareMap hardwareMap) {
        pollen = new Pollen(hardwareMap);
        nectar = new Nectar(hardwareMap);
    }

    public void update(Gamepad gamepad1, Gamepad gamepad2) {

        // Pollen shooter - X button
        if (gamepad1.x) {
            pollen.shootPollen();
        } else {
            pollen.stopShooting();
        }

        // Nectar shooter - B button
        if (gamepad1.b) {
            nectar.shootNectar();
        } else {
            nectar.stopShooting();
        }

        // Update both shooters
        pollen.update();
        nectar.update();
    }

    public void stop() {
        pollen.stopFlywheel();
        nectar.stopFlywheel();
    }
}