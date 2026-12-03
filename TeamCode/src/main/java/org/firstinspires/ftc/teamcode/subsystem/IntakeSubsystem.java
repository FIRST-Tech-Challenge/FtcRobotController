package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** 进料滚轮：只有“转 / 反转 / 停”，不需要位置传感器和 PID。 */
public class IntakeSubsystem implements Subsystem {
    public static final double INTAKE_POWER = 0.3;
    private final DcMotor motor;

    public IntakeSubsystem(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, "intakeMotor");
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);
    }

    public void intake()  { motor.setPower(INTAKE_POWER); }
    public void outtake() { motor.setPower(-INTAKE_POWER); }   // 吐出来，卡住时用
    public void stop()    { motor.setPower(0); }
}