package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;
import java.util.function.DoubleSupplier;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;

public class ManualDrive extends CommandBase {
    private static final double DEADBAND = 0.05;
    private final DriveSubsystem drive;
    private final DoubleSupplier forward;
    private final DoubleSupplier strafe;
    private final DoubleSupplier turn;

    public ManualDrive(DriveSubsystem drive, DoubleSupplier forward,
                       DoubleSupplier strafe, DoubleSupplier turn) {
        this.drive = drive;
        this.forward = forward;
        this.strafe = strafe;
        this.turn = turn;
        addRequirements(drive);
    }

    @Override
    public void execute() {
        // Read the current stick positions on every scheduler cycle.
        drive.drive(applyDeadband(forward.getAsDouble()),
                applyDeadband(strafe.getAsDouble()),
                applyDeadband(turn.getAsDouble()));
    }

    private static double applyDeadband(double value) {
        if (Math.abs(value) <= DEADBAND) {
            return 0;
        }
        return Math.copySign((Math.abs(value) - DEADBAND) / (1 - DEADBAND), value);
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        drive.stop();
    }
}
