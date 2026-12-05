package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * Simple drive autonomous for the BioBuzz StarterBot: drive forward for 2 seconds and stop.
 * Hardware setup and drive math come from BioBuzzRobotBase. Nothing else moves.
 */
@Autonomous(name = "driveAutonomous", group = "StarterBot", preselectTeleOp = "Mec BioBuzz StarterBot Teleop")
//@Disabled
public class DriveAutonomous extends BioBuzzRobotBase {

    static final double DRIVE_DURATION = 1;
    static final double DRIVE_POWER = 0.5;

    private final ElapsedTime runtime = new ElapsedTime();

    @Override
    public void init() {
        initHardware();
        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void start() {
        runtime.reset();
    }

    @Override
    public void loop() {
        if (runtime.seconds() < DRIVE_DURATION) {
            mecanumDrive(DRIVE_POWER, 0, 0);
        } else {
            mecanumDrive(0, 0, 0);
        }

        telemetry.addData("Time", "%.1f s", runtime.seconds());
        telemetry.addData("Motors", "LF=%.2f RF=%.2f LB=%.2f RB=%.2f", leftFrontPower, rightFrontPower, leftBackPower, rightBackPower);
    }

    @Override
    public void stop() {
        mecanumDrive(0, 0, 0);
    }
}
