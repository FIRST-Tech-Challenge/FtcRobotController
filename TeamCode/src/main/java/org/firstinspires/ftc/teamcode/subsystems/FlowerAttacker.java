package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;


public class FlowerAttacker {
    private CRServo flowerattacker;

    public FlowerAttacker(HardwareMap hardwaremap) {
        flowerattacker = hardwaremap.get(CRServo.class, "flowerattacker");
    }

    public void power(double power, boolean button) {
        if (button) {
            flowerattacker.setPower(power);
        } else {
            flowerattacker.setPower(0);

        }
    }
}