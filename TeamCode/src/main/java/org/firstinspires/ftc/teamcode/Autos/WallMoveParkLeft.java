package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.helperclasses.MyRobot;

@Autonomous(name = "WallLeft", group = "")
public class WallMoveParkLeft extends LinearOpMode {

   ElapsedTime loop = new ElapsedTime();

    MyRobot myRobot = new MyRobot();

    @Override
    public void runOpMode()  {

        myRobot.init(hardwareMap);

        waitForStart();


        loop.reset();
        myRobot.pauseForSeconds(0,loop);

        myRobot.setPower(0.5);

        loop.reset();
        myRobot.pauseForSeconds(0.35,loop);

       myRobot.setPower(0);

    }

}
