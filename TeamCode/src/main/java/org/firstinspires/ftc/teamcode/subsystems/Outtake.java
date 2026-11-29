package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Outtake {
    private DcMotor outtakeMotor;
    public Outtake(HardwareMap hardwareMap) {
        outtakeMotor = hardwareMap.get(DcMotor.class, "outtake");
    }
    public void power(double power, boolean button) {
        if (button) {
            outtakeMotor.setPower(Math.max(-1.0, Math.min(1.0, power)));
        } else {
            outtakeMotor.setPower(0);

        }
    }
}
