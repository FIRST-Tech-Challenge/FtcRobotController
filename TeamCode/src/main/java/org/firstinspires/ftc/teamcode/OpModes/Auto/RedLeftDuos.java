package org.firstinspires.ftc.teamcode.OpModes.Auto;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Helpers.MoveToPosition;
import org.firstinspires.ftc.teamcode.Mechanism.Drivetrain;
import org.firstinspires.ftc.teamcode.Mechanism.Flywheel;
import org.firstinspires.ftc.teamcode.Mechanism.Intake;

@Autonomous(name="RedLeftDuos", group="Autonomous")
public class RedLeftDuos extends OpMode {
    private Drivetrain dt;
    private Flywheel flywheel;
    private MoveToPosition motionController;
    private MoveToPosition.Pose currentTarget;
    private Intake i;
    private double[] errThreshold = {
            1.5, 1.5, 0.05 //cm,cm,radians
    };
    private double[] maxVel = {
            0.6,0.6,0.35
    };

    ElapsedTime timer;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        dt = new Drivetrain(hardwareMap);
        dt.odo.reset();
        motionController = new MoveToPosition();
        motionController.dt = dt;

        i = new Intake(hardwareMap);
        flywheel = new Flywheel(hardwareMap);

        motionController.dt = dt;

        timer = new ElapsedTime();
    }
    @Override
    public void init_loop(){
        timer.reset();
    }
    String step = "Set First Act";
    @Override
    public void loop() {

        dt.updateOdo();

        switch (step) {
            case "Set First Act":
                flywheel.setFlywheelRPM(3000);
                i.runIInTIn();
                step = "Shooting";
                if (timer.seconds() > 3.5)
                    step = "Execute First Act";
                break;
            case "Execute First Act":
                flywheel.setFlywheelRPM(0);
                i.CEASEALLINTAKING();
                step = "Set Second Act";
                break;
            case "Set Second Act":
                motionController.start(new MoveToPosition.Pose(200.0, 50.8,0), errThreshold, maxVel);
                step = "Execute Second Act";
                break;
            case "Execute Second Act":
                motionController.update();
                step = "End";
                break;
            case "End": //end
                break;
        }

        telemetry.addData("step", step);
        telemetry.addData("Timer", timer.seconds());
        telemetry.addLine(dt.toString());
        telemetry.update();
    }

}


