package org.firstinspires.ftc.teamcode.opmodes;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.commands.ManualDrive;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;

@TeleOp(name = "Manual Drive", group = "Command Based")
public class ManualDriveTeleOp extends CommandOpMode {
    private DriveSubsystem drive;

    @Override
    public void initialize() {
        drive = new DriveSubsystem(hardwareMap);
        drive.setDefaultCommand(new ManualDrive(
                drive,
                () -> -gamepad1.left_stick_y,
                () -> gamepad1.left_stick_x,
                () -> gamepad1.right_stick_x
        ));

        telemetry.addData("Status", "Manual Drive ready");
        telemetry.addData("Controls", "Left stick: move; right stick X: turn");
        telemetry.update();
    }

    @Override
    public void runOpMode() throws InterruptedException {
        try {
            super.runOpMode();
        } finally {
            // Explicitly stop motors even if the OpMode exits unexpectedly.
            try {
                if (drive != null) {
                    drive.stop();
                }
            } finally {
                reset();
            }
        }
    }
}
