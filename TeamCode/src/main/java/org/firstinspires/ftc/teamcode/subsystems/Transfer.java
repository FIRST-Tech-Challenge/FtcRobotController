package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Transfer {
    private DcMotor transferMotor;

    /**
     *
     * @param hardwareMap - Parameter of hardware map to pass into
     */

    public Transfer(HardwareMap hardwareMap) {
        transferMotor = hardwareMap.get(DcMotor.class, "transfer");
    }
    public void power(double power, boolean button) {
        // If the button is held, power motor to power else set power to 0
        if (button) {
            // Limits power value to between -1 and 1
            transferMotor.setPower(Math.max(-1.0, Math.min(1.0, power)));
        } else {
            transferMotor.setPower(0);

        }
    }
}
