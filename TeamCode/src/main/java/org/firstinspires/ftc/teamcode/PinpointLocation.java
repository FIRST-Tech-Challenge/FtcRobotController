package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.helperclasses.MyRobot;

@Autonomous
public class PinpointLocation extends LinearOpMode {

    MyRobot myRobot = new MyRobot();


    @Override
    public void runOpMode() throws InterruptedException {

        //setup hardwaremap
        myRobot.init(hardwareMap);

        waitForStart();

        //get intial position
        Pose2D initalPosition = myRobot.getPosition();
        telemetry.addData("iPosition", initalPosition.getX(DistanceUnit.MM));
        telemetry.update();

        //start the movement
        myRobot.setPower(0.25);

        while(true) {

            //check the position
            Pose2D currentPosition = myRobot.getPosition();
            telemetry.addData("cPosition", currentPosition.getX(DistanceUnit.MM));
            telemetry.update();
            if(currentPosition.getX(DistanceUnit.MM) < initalPosition.getX(DistanceUnit.MM) - 500) {
                break;
            }


        }

        //when position reached stop
        myRobot.setPower(0);

    }
}
