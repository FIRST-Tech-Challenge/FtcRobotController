package org.firstinspires.ftc.teamcode.Developing;

import static android.os.SystemClock.sleep;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Mechanisms.RobotHardware;

@Autonomous
public class ElaborateAutonomous2 extends OpMode {
    private final RobotHardware robot = new RobotHardware();
    public final int LAUNCHER_TARGET_VELOCITY = 1400; //2678 RPM
    public final int LAUNCHER_MIN_VELOCITY = 950; //2571 RPM //1200
    public double intakePower = 1.0;

    enum State {
        START,
        SHOOT_BALLS,
        LEAVE_STARTING_POSITION,
        COLLECT_POLLEN_FROM_PERIMETER,
        PARK,
        FINISHED
    }

    ElaborateAutonomous2.State state = ElaborateAutonomous2.State.START;

    @Override
    public void init() {
        robot.init(hardwareMap);
        state = ElaborateAutonomous2.State.START;
        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void start() {
        switch (state) {
            case START:
                telemetry.addLine("Started Program");
                state = ElaborateAutonomous2.State.SHOOT_BALLS;
                break;
            case SHOOT_BALLS:
                // Shoots balls from the position
                robot.setLauncherVelocity(LAUNCHER_TARGET_VELOCITY);
                // Wait until the launcher reaches the minimum velocity
                while (robot.getLauncherVelocity() < LAUNCHER_MIN_VELOCITY) {
                    sleep(1);
                }
                robot.setWindmillPower(1.0);
                sleep(3000);
                state = ElaborateAutonomous2.State.LEAVE_STARTING_POSITION;
                break;
            case LEAVE_STARTING_POSITION:
                //moves the robot forward
                robot.mecanumDrive(0.0, 0.0, 1.0, "rotate90");
                state = ElaborateAutonomous2.State.COLLECT_POLLEN_FROM_PERIMETER;
                break;
            case COLLECT_POLLEN_FROM_PERIMETER:
                //collects pollen from flower
                robot.setIntakePower(1.0);
                robot.mecanumDrive(1.0, 0.0, 0.0, 0.5);
                state = ElaborateAutonomous2.State.PARK;
                break;
            case PARK:
                robot.mecanumDrive(-1.0,0.0,0.0,0.5);
                robot.mecanumDrive(0.0,0.0,-1.0,"rotate90");
                state = ElaborateAutonomous2.State.FINISHED;
                break;
            default:
                telemetry.addLine("Autonomous Mode Completed!");
                stop();
        }
    }

    @Override
    public void loop() {
        robot.setIntakePower(intakePower);
        telemetry.addData("Current State", state);
    }

}
