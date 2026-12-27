package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.DeferredCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.LambdaCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.NewIMU;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.FlowerEater;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Lifter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

import java.util.Arrays;
import java.util.Collections;

public class Robot {

    private final Drivetrain drivetrain;
    private final Intake intake;
    private final Feeder feeder;
    private final Transfer transfer;
    private final Launcher launcher;
    private final Lifter lifter;
    private final FlowerEater flowerEater;
    private final Telemetry telemetry;
    private final NewIMU imu;

    public Robot(HardwareMap hardwareMap, Telemetry telemetry) {
        imu = new NewIMU(hardwareMap, "imu");
        drivetrain = new Drivetrain(hardwareMap, "frontLeft", "frontRight", "backLeft", "backRight", imu);
        intake = new Intake(hardwareMap, "rightIntake", "leftIntake");
        feeder = new Feeder(hardwareMap, "leftFeeder", "rightFeeder");
        transfer = new Transfer(hardwareMap, "auger", "elevator");
        launcher = new Launcher(hardwareMap, "flywheel", "turret", "switcher", "webcam");
        // launcher.setDefaultCommand(autoaim()); TODO: Fix
        lifter = new Lifter(hardwareMap, "lifterLifter", "lifterGate", "lifterUp", "lifterDown");
        flowerEater = new FlowerEater(hardwareMap, "flowerEater");
        this.telemetry = telemetry;
    }

    public void drive(Drivetrain.DriveState state, GamepadEx gamepad, double limiter) {
        if (state == Drivetrain.DriveState.ROBOT_CENTRIC) {
            drivetrain.driveRobotCentric(gamepad, limiter);
        } else if (state == Drivetrain.DriveState.FIELD_CENTRIC) {
            drivetrain.driveFieldCentric(gamepad, limiter);
        } else {
            throw new IllegalArgumentException("Not a valid Drive State");
        }
    }

    public Command startIntake() {
        return new InstantCommand(intake::start);
    }

    public Command stopIntake() {
        return new InstantCommand(intake::stop);
    }

    public Command ejectIntake() {
        return new InstantCommand(intake::eject);
    }

    public Command startFeeder() {
        return new InstantCommand(feeder::start);
    }

    public Command stopFeeder() {
        return new InstantCommand(feeder::stop);
    }

    public Command ejectFeeder() {
        return new InstantCommand(feeder::eject);
    }

    public Command lowerFlowerEater() {
        return new InstantCommand(flowerEater::lowerFlowerEater);
    }
    public Command raiseFlowerEater() {
        return new InstantCommand(flowerEater::raiseFlowerEater);
    }

    public Command startTransfer() {
        return new InstantCommand(transfer::start);
    }

    public Command stopTransfer() {
        return new InstantCommand(transfer::stop);
    }

    public Command ejectTransfer() {
        return new InstantCommand(transfer::eject);
    }

    public Command startLauncher() {
        return new InstantCommand(launcher::startLauncher);
    }

    public Command stopLauncher() {
        return new InstantCommand(launcher::stopLauncher);
    }

    public Command increaseLauncherSpeed() {
        return new InstantCommand(launcher::increaseShootVel);
    }

    public Command setLauncherVelocity(Launcher.LauncherVelocity velocity) {
        return new InstantCommand(() -> launcher.setVelocity(velocity));
    }

    public Command decreaseLauncherSpeed() {
        return new InstantCommand(launcher::decreaseShootVel);
    }

    /**
     * Bind with whenHeld: on release, each mechanism goes back to what it was doing before
     */
    public Command loadAndSpinUp() {
        return new CommandBase() {
            private Intake.IntakeState intakeBefore;
            private Transfer.TransferState transferBefore;
            private boolean launcherWasRunning;

            @Override
            public void initialize() {
                intakeBefore = intake.getIntakeState();
                transferBefore = transfer.getTransferState();
                launcherWasRunning = launcher.isRunning();
                intake.start();
                transfer.start();
                launcher.startLauncher();
            }

            @Override
            public void end(boolean interrupted) {
                if (intake.getIntakeState() == Intake.IntakeState.ON) intake.setState(intakeBefore);
                if (transfer.getTransferState() == Transfer.TransferState.ON)
                    transfer.setState(transferBefore);
                if (launcher.isRunning() && !launcherWasRunning) launcher.stopLauncher();
            }
        };
    }

    /**
     * Bind with whenHeld: on release, each mechanism goes back to what it was doing before
     */
    public Command ejectAll() {
        return new CommandBase() {
            private Transfer.TransferState transferBefore;
            private Intake.IntakeState intakeBefore;
            private Feeder.FeederState feederBefore;

            @Override
            public void initialize() {
                transferBefore = transfer.getTransferState();
                intakeBefore = intake.getIntakeState();
                feederBefore = feeder.getFeederState();
                transfer.eject();
                intake.eject();
                feeder.eject();
            }

            @Override
            public void end(boolean interrupted) {
                if (transfer.getTransferState() == Transfer.TransferState.REVERSE)
                    transfer.setState(transferBefore);
                if (intake.getIntakeState() == Intake.IntakeState.REVERSE)
                    intake.setState(intakeBefore);
                if (feeder.getFeederState() == Feeder.FeederState.REVERSE)
                    feeder.setState(feederBefore);
            }
        };
    }

    public Command resetTurret() {
        return new InstantCommand(launcher::resetTurret);
    }

    public Command autoaim() {
        return new DeferredCommand(() -> {
            AprilTagClusterDetection cluster = launcher.getCluster();
            if (cluster == null) return new InstantCommand();
            return new InstantCommand(() -> launcher.aim(cluster));
        }, Collections.singletonList(launcher));
    }

    public Command setSwitcher(Launcher.SwitcherPosition position) {
        return new InstantCommand(() -> launcher.setPosition(position));
    }

    public Command raiseLifter() {
        return new LambdaCommand()
                .setIsFinished(() -> lifter.getLimitSwitches()[1]);
    }

    public Command lowerLifter() {
        return new LambdaCommand()
                .setExecute(lifter::lower)
                .setIsFinished(() -> lifter.getLimitSwitches()[0]);
    }

    public Command openGate() {
        return new InstantCommand(lifter::openGate);
    }

    public Command closeGate() {
        return new InstantCommand(lifter::closeGate);
    }

    public Command downGate() {
        return new InstantCommand(lifter::downGate);
    }

    public Intake.IntakeState getIntakeState() {
        return intake.getIntakeState();
    }

    public Feeder.FeederState getFeederState() {
        return feeder.getFeederState();
    }

    public Transfer.TransferState getTransferState() {
        return transfer.getTransferState();
    }

    public boolean isLauncherActive() {
        return launcher.isRunning();
    }

    public double getLauncherVelocity() {
        return launcher.getVelocity();
    }

    public Launcher.SwitcherPosition getSwitcherPosition() {
        return launcher.getSwitcherPosition();
    }

    public boolean isLifterDown() {
        return lifter.getLimitSwitches()[0];
    }

    public Lifter.GatePosition getGatePosition() {
        return lifter.getGatePosition();
    }

    public FlowerEater.EaterPosition getFlowerEaterPosition() {
        return flowerEater.getFlowerEaterPosition();
    }

    public void getTelemetry() {
        telemetry.addLine("--------------------");
        telemetry.addData("Launcher Target", launcher.getTargetVelocity());
        telemetry.addData("Launcher Velocity", launcher.getVelocity());
        telemetry.addData("Launcher Power", launcher.getPower());
        telemetry.addData("Launcher At Speed", launcher.isAtSpeed());
        telemetry.addData("Switcher Position", launcher.getSwitcherPosition());
        telemetry.addData("Turret Angle", launcher.getAngle());
        telemetry.addData("Detection Angle", launcher.getClusterAngle());
        telemetry.addLine("--------------------");
        telemetry.addData("Intake State", intake.getIntakeState());
        telemetry.addData("Transfer State", transfer.getTransferState());
        telemetry.addData("Feeder Power", feeder.getPower());
        telemetry.addLine("--------------------");
        telemetry.addData("Lifter Power", lifter.getLifterPower());
        telemetry.addData("Lifter Limit Switches", Arrays.toString(lifter.getLimitSwitches()));
        telemetry.addData("Gate Position", lifter.getGatePosition());
    }
}
