package org.firstinspires.ftc.teamcode.OpModes.Auto;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Helpers.MoveToPosition;
import org.firstinspires.ftc.teamcode.Mechanism.Drivetrain;

@Autonomous(name="mtpTest", group="Autonomous")
public class mtpTest extends OpMode {
    private Drivetrain dt;

    private double[] errThreshold = {
            1.5, 1.5, 0.03 //cm,cm,radians CHANGETHE ANGLE OF ERROR TO TEST IF THIS WORKS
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

    private int step= 0;

    @Override
    public void loop() {

        dt.updateOdo();

        switch (step) {
            case 0:
                motionController.start(new MoveToPosition.Pose(0, -50, 0), errThreshold, maxVel);
                step = 1;
                break;
            case 1:
                motionController.start(new MoveToPosition.Pose(-25, -50, 0), errThreshold, maxVel);
                step = 11;
                break;
            case 2:
                motionController.start(new MoveToPosition.Pose(-25, -50, 0.5*Math.PI), errThreshold, maxVel);
                step = 12;
                break;
            case 10: //first movement
                if (motionController.update())
                    step = 1;
                break;
            case 11: //second movement
                if (motionController.update())
                    step = 20;
                break;
            case 12: //final movement
                if (motionController.update())
                    step = 20;
                break;
            case 20: //end
                break;
        }




        if (!started) {
            motionController.start(new MoveToPosition.Pose(50, 0, 0), errThreshold, maxVel);
            started = true;
        }
        if (!done) {
            done = motionController.update();
        } else dt.robotOrientedDrive(0,0,0);


        telemetry.addData("Step", step);
        telemetry.addData("done", done);
        telemetry.addData("pos", java.util.Arrays.toString(dt.getPositionRaw()));
        telemetry.addData("Drivetrain", dt.toString());
        telemetry.update();
    }

}


