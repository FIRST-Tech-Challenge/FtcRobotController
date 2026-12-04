package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.LauncherConfig;
import org.firstinspires.ftc.teamcode.RobotConstants;

/*
 * INTAKE - the intake roller plus the transfer that carries balls up to the gate.
 *
 * on() runs both at the same powers as SimpleShootTest (FEED_INTAKE_POWER, TRANSFER_POWER).
 */
public class Intake implements Subsystem {

    private final HardwareMap hardwareMap;
    private final Telemetry telemetry;

    private DcMotor intake, transfer;
    private boolean running = false;

    public Intake(HardwareMap hardwareMap, Telemetry telemetry) {
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;
    }

    @Override
    public void init() {
        intake = hardwareMap.get(DcMotor.class, RobotConstants.INTAKE_MOTOR);
        transfer = hardwareMap.get(DcMotor.class, RobotConstants.TRANSFER_MOTOR);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void update() {
        telemetry.addData("Intake + transfer", running ? "on" : "off");
    }

    @Override
    public void stop() {
        off();
    }

    public void toggle() {
        if (running) off(); else on();
    }

    public void on() {
        running = true;
        intake.setPower(LauncherConfig.FEED_INTAKE_POWER);
        transfer.setPower(LauncherConfig.TRANSFER_POWER);
    }

    public void off() {
        running = false;
        intake.setPower(0);
        transfer.setPower(0);
    }
}
