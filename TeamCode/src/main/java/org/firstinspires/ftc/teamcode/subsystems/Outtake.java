package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Outtake {
    private DcMotor outtakeMotor;

    /**
     *
     * @param hardwareMap - Parameter of hardware map to pass into
     */
    public Outtake(HardwareMap hardwareMap) {
        outtakeMotor = hardwareMap.get(DcMotor.class, "outtake");
    }
    public void power(double power, boolean button) {
        // If the button is held, power motor to power else set power to 0
        if (button) {
            // Limits power value to between -1 and 1
            outtakeMotor.setPower(Math.max(-1.0, Math.min(1.0, power)));
        } else {
            outtakeMotor.setPower(0);

        }
    }
}
