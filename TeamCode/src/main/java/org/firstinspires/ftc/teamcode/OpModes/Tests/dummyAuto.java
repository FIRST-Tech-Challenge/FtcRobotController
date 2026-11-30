package org.firstinspires.ftc.teamcode.OpModes.Tests;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Components.Drivetrain;
import org.firstinspires.ftc.teamcode.Components.Odometry;
import org.firstinspires.ftc.teamcode.Components.Pathfinder;
import org.firstinspires.ftc.teamcode.tools.Point;

import java.util.ArrayList;

@Autonomous(name = "dummyAuto")
public class dummyAuto extends OpMode {

    Drivetrain dr;
    Odometry odo;
    Pathfinder path;
    Gamepad gmpad;

    ArrayList<Point> myPath = new ArrayList<Point>();

    @Override
    public void init() {

        dr = new Drivetrain(hardwareMap, gmpad);
        odo = new Odometry(hardwareMap);
        path = new Pathfinder();

        myPath.add(new Point(100, 500, 0));

    }

    @Override
    public void loop() {

        odo.update();
        dr.updateAuto(new Point(path.xMov, path.yMov, path.headMov), odo.cur0);
        path.update(new Point(odo.curX,odo.curY,odo.cur0));

        path.continueSequence(myPath);

    }



}
