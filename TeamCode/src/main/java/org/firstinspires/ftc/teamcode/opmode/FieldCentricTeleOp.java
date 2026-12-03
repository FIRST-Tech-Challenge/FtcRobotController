package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.command.Command;
import org.firstinspires.ftc.teamcode.command.CommandScheduler;
import org.firstinspires.ftc.teamcode.command.DefaultDriveCommand;
import org.firstinspires.ftc.teamcode.command.InstantCommand;
import org.firstinspires.ftc.teamcode.input.GamepadEx;
import org.firstinspires.ftc.teamcode.sensor.RobotIMU;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.utils.LoopDiagnostics;

/**
 * Field-centric mecanum TeleOp — also the showcase for the command framework.
 *
 * <p>Instead of driving directly in the loop, it registers a {@link DriveSubsystem} with the
 * {@link CommandScheduler} and gives it a {@link DefaultDriveCommand} as its default command.
 * The scheduler runs that default whenever nothing else owns the drivetrain. When the game is
 * known, schedule mechanism commands on button presses here — they run concurrently with driving
 * (and any command that requires the drivetrain will automatically take it over).
 *
 * <p>Controls (gamepad1):
 * <ul>
 *   <li>Left stick   — translate relative to the field</li>
 *   <li>Right stick X — rotate</li>
 *   <li>Options      — reset field-forward to the current heading</li>
 * </ul>
 */
@TeleOp(name = "Field-Centric TeleOp", group = "Drive")
public class FieldCentricTeleOp extends LinearOpMode {

    @Override
    public void runOpMode() {
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        LoopDiagnostics loop = new LoopDiagnostics();
        CommandScheduler scheduler = new CommandScheduler();
        try {
            RobotIMU imu = new RobotIMU(hardwareMap);
            GamepadEx driver = new GamepadEx(gamepad1);

            // Default command = field-centric joystick driving whenever the drive is idle.
            scheduler.setDefaultCommand(drive, new DefaultDriveCommand(drive, gamepad1, imu));

            // Edge-detected binding: reset heading once per OPTIONS press (not every loop it's held).
            scheduler.whenPressed(driver, GamepadEx.Button.OPTIONS, new InstantCommand(imu::reset));

            // Bind mechanism commands the same way once the game is known, e.g.:
            //   scheduler.whenPressed(driver, GamepadEx.Button.A, new ArmToPresetCommand(arm, ...));

            telemetry.addLine("Field-centric ready. Press ▶ START.");
            telemetry.update();

            waitForStart();
            if (isStopRequested()) {
                return;
            }
            imu.reset(); // current facing becomes "field forward"

            while (opModeIsActive()) {
                loop.begin();
                scheduler.run(); // also polls gamepad bindings for us

                telemetry.addData("heading", "%.1f deg", imu.getHeadingDegrees());
                int commandIndex = 0;
                for (Command command : scheduler.getScheduledCommands()) {
                    LoopDiagnostics.addCommand(telemetry, "command " + (++commandIndex) + " ", command);
                }
                loop.addTo(telemetry);
                telemetry.update();
            }
        } finally {
            try {
                scheduler.cancelAll();
            } finally {
                drive.stop();
            }
        }
    }
}
