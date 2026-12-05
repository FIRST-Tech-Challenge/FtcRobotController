package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

// Imports the classes in the subsystem folder
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.FlowerAttacker;

public class RobotThink {
    // Create an object of each subsystem
    public final Intake intake;
    public final Drivetrain drivetrain;
    public final Transfer transfer;
    public final Outtake outtake;
    public final FlowerAttacker flowerattacker;

    public RobotThink(HardwareMap hardwareMap) {
        // define hardware map for each object
        intake = new Intake(hardwareMap);
        drivetrain = new Drivetrain(hardwareMap);
        transfer = new Transfer(hardwareMap);
        outtake = new Outtake(hardwareMap);
        flowerattacker = new FlowerAttacker(hardwareMap);
    }
}
