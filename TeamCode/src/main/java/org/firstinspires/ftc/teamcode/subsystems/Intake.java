package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.DcMotor;

public class Intake {
     // defining and creating intake object
    private DcMotor intakeMotor;

    /**
     *
     * @param hardwareMap - Parameter of hardware map to pass into
     */
    public Intake(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotor.class, "intake");
    }
    public void power(double power, boolean button) {
        // If the button is held, power motor to power else set power to 0
        if (button) {
            // Limits power value to between -1 and 1
            intakeMotor.setPower(Math.max(-1.0, Math.min(1.0, power)));
        } else {
            intakeMotor.setPower(0);

        }
    }
}
