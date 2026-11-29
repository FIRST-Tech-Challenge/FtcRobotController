package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

// Imports the classes in the subsystem folder
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

public class Robot {
    // Create an object of each subsystem
    public final Intake intake;
    public final Drivetrain drivetrain;
    public final Transfer transfer;
    public final Outtake outtake;

    public Robot(HardwareMap hardwareMap) {
        // define hardware map for each object
        intake = new Intake(hardwareMap);
        drivetrain = new Drivetrain(hardwareMap);
        transfer = new Transfer(hardwareMap);
        outtake = new Outtake(hardwareMap);
    }
}
