package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.command.Command;
import org.firstinspires.ftc.teamcode.command.CommandScheduler;
import org.firstinspires.ftc.teamcode.command.InstantCommand;
import org.firstinspires.ftc.teamcode.command.Move;
import org.firstinspires.ftc.teamcode.command.SequentialCommandGroup;
import org.firstinspires.ftc.teamcode.command.WaitCommand;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.utils.DashboardField;
import org.firstinspires.ftc.teamcode.utils.LoopDiagnostics;

/**
 * Example autonomous demonstrating the command framework with encoder odometry + IMU.
 *
 * <p>Drives a small square using {@link SequentialCommandGroup}: pose targets are tracked
 * by {@link Odometry} using two dead wheels and the REV Hub IMU.
 * Use this as a template — swap in your own command sequence.
 */
@Autonomous(name = "Auto Example", group = "Auto")
public class AutoExample extends LinearOpMode {

    @Override
    public void runOpMode() {
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        LoopDiagnostics loop = new LoopDiagnostics();
        CommandScheduler scheduler = new CommandScheduler();
        try {
            drive.setSlewEnabled(false); // harmless compatibility setting; auto commands use raw drive
            Odometry odometry = new Odometry(hardwareMap);

            Move move = new Move(drive);
            DashboardField field = new DashboardField();

            Command routine = new SequentialCommandGroup(
                    move.moveToPosition(odometry, 24, 0, 0, 3000),    // forward 24"
                    new WaitCommand(0.3),
                    move.moveToPosition(odometry, 24, 24, 90, 3000),  // strafe + turn
                    new WaitCommand(0.3),
                    move.moveToPosition(odometry, 0, 0, 0, 4000),     // return home
                    new InstantCommand(() -> telemetry.addLine("Routine complete"))
            );

            telemetry.addLine("Auto ready. Press ▶ START.");
            telemetry.update();

            waitForStart();
            if (isStopRequested()) {
                return;
            }
            odometry.resetPosition();
            scheduler.schedule(routine);

            while (opModeIsActive() && scheduler.isScheduled(routine)) {
                loop.begin();
                scheduler.run();
                field.draw(odometry); // visualize the path on the dashboard
                telemetry.addData("pose", "x %.1f  y %.1f  h %.1f",
                        odometry.getX(), odometry.getY(), odometry.getHeadingDegrees());
                LoopDiagnostics.addCommand(telemetry, "auto ", routine);
                loop.addTo(telemetry);
                telemetry.update();
            }

            scheduler.cancelAll();
            LoopDiagnostics.addCommand(telemetry, "auto ", routine);
            telemetry.update();
        } finally {
            try {
                scheduler.cancelAll();
            } finally {
                drive.stop();
            }
        }
    }
}
