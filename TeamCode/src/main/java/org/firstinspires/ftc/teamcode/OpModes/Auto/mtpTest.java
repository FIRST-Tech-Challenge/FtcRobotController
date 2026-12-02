package org.firstinspires.ftc.teamcode.OpModes.Auto;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Helpers.MoveToPosition;
import org.firstinspires.ftc.teamcode.Mechanism.Drivetrain;

@Autonomous(name="mtpTest", group="Autonomous")
public class mtpTest extends OpMode {
    private Drivetrain dt;

    private double[] errThreshold = {
            1.5, 1.5, 0.0174 //cm,cm,radians
    };
    private double[] maxVel = {
            0.6,0.6,0.35
    };
    private boolean started, done = false;
    private MoveToPosition motionController;

    @Override
    public void init() {
        dt = new Drivetrain(hardwareMap);
        motionController = new MoveToPosition();

        motionController.dt = dt;


    }

    @Override
    public void init_loop(){

        telemetry.addData("Odo Pos:", dt.toString());
    }
    @Override
    public void loop() {

        dt.updateOdo();

        motionController.start(new MoveToPosition.Pose(0,20,0), errThreshold, maxVel);
        if (!started) {
            motionController.start(new MoveToPosition.Pose(0, 20, 0), errThreshold, maxVel);
            started = true;
        }
        if (!done) {
            done = motionController.update();
        }

        telemetry.addData("Drivetrain:", dt.toString());
        telemetry.update();
    }

}


