package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.utils.LoopDiagnostics;

/**
 * Driver-controlled mecanum OpMode — the robot's main TeleOp entry point.
 *
 * <p>This is the <b>minimal</b> driving example: it talks to the {@link DriveSubsystem} directly,
 * without the command scheduler. For the scheduler/default-command pattern (recommended once you
 * add mechanisms) see {@code FieldCentricTeleOp}.
 *
 * <p>Controls (gamepad1):
 * <ul>
 *   <li>Left stick   — translate (forward / strafe)</li>
 *   <li>Right stick X — rotate</li>
 * </ul>
 *
 * <p>This is robot-centric driving: "forward" is always the front of the robot.
 * Wiring, motor names and direction reversals come from {@link org.firstinspires.ftc.teamcode.utils.Constants}.
 */
@TeleOp(name = "Mecanum TeleOp", group = "Drive")
public class MecanumTeleOp extends LinearOpMode {

    @Override
    public void runOpMode() {
        // Builds the drivetrain from the FTC HardwareMap (FL, FR, RL, RR).
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        LoopDiagnostics loop = new LoopDiagnostics();
        try {

            telemetry.addLine("Initialized. Press ▶ START.");
            telemetry.update();

            waitForStart();
            if (isStopRequested()) {
                return;
            }

            while (opModeIsActive()) {
                loop.begin();
                double forward = -gamepad1.left_stick_y; // stick up is negative, so negate
                double strafe = gamepad1.left_stick_x;
                double turn = -gamepad1.right_stick_x; // drive turn is CCW-positive

                double[] powers = drive.drive(forward, strafe, turn);

                telemetry.addData("input", "fwd %.2f  strafe %.2f  turn %.2f", forward, strafe, turn);
                telemetry.addData("FL / FR", "%.2f / %.2f", powers[0], powers[1]);
                telemetry.addData("RL / RR", "%.2f / %.2f", powers[2], powers[3]);
                loop.addTo(telemetry);
                telemetry.update();
            }
        } finally {
            drive.stop();
        }
    }
}
