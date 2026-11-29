package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

public class Robot {
    public final Intake intake;
    public final Drivetrain drivetrain;
    public final Transfer transfer;
    public final Outtake outtake;
    public Robot(HardwareMap hardwareMap) {
        intake = new Intake(hardwareMap);
        drivetrain = new Drivetrain(hardwareMap);
        transfer = new Transfer(hardwareMap);
        outtake = new Outtake(hardwareMap);
    }
}
