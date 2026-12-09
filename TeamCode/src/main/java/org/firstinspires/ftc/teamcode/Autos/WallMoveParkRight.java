package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.helperclasses.MyRobot;

@Autonomous(name = "WallRight", group = "")
public class WallMoveParkRight extends LinearOpMode {

    ElapsedTime loop = new ElapsedTime();

    MyRobot myRobot = new MyRobot();

    @Override
    public void runOpMode() throws InterruptedException {

        myRobot.init(hardwareMap);

        waitForStart();

        myRobot.pauseForSeconds(0,loop);

        myRobot.setPower(0.5);

        myRobot.pauseForSeconds(1.1,loop);

        myRobot.setPower(0);

    }
}
