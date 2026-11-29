package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Transfer {
    private DcMotor transferMotor;
    public Transfer(HardwareMap hardwareMap) {
        transferMotor = hardwareMap.get(DcMotor.class, "transfer");
    }
    public void power(double power, boolean button) {
        if (button) {
            transferMotor.setPower(Math.max(-1.0, Math.min(1.0, power)));
        } else {
            transferMotor.setPower(0);

        }
    }
}
