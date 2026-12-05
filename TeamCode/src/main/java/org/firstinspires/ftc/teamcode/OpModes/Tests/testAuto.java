package org.firstinspires.ftc.teamcode.OpModes.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Components.Drivetrain;
import org.firstinspires.ftc.teamcode.Components.Odometry;
import org.firstinspires.ftc.teamcode.Components.Pathfinder;
import org.firstinspires.ftc.teamcode.tools.Point;

import java.util.ArrayList;

@Autonomous(name="FIND ME A PATH")
public class testAuto extends OpMode {

    Drivetrain dr;
    Odometry odo;
    Pathfinder path;

    ArrayList<Point> myPath = new ArrayList<Point>();

    @Override
    public void init() {
        dr = new Drivetrain(hardwareMap, gamepad1);
        odo = new Odometry(hardwareMap);
        path = new Pathfinder();

        myPath.add(new Point(400,0,0));
        myPath.add(new Point(400,200,180));


//        myPath.add(new Point(400,0,0));
//        myPath.add(new Point(600,-200,0));
//        myPath.add(new Point(800,0,0));

    }

    @Override
    public void loop() {

        odo.update();
        dr.updateAuto(new Point(path.xMov, path.yMov, path.headMov), odo.cur0);
        path.update(new Point(odo.curX,odo.curY,odo.cur0));

        path.continueSequence(myPath);

        telemetry.addData("is at pos?? ", path.checkTarPos());
        telemetry.addData("my point ", myPath.get(path.count).x);
        telemetry.addData("down for the count", path.count);
        telemetry.addData("curPosX: ", odo.curX);
        telemetry.addData("curPosY: ", odo.curY);
        telemetry.addData("curPosTheta: ", odo.cur0);

        telemetry.addData("tarPosX: ", path.tarX);
        telemetry.addData("tarPosY: ", path.tarY);
        telemetry.addData("tarPosTheta: ", path.tarHead);

        telemetry.addData("the evil evil value: ", (path.tarHead%360) - (odo.cur0%360));
        telemetry.addData("headMov ", path.headMov);






    }
}
