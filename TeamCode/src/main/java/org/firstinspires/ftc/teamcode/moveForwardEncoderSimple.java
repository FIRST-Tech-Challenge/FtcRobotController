package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.helperclasses.RobotMovement;

public class moveForwardEncoderSimple extends LinearOpMode {
    ElapsedTime runTime = new ElapsedTime();
    RobotMovement robotMovement;
    GoBildaPinpointDriver pinpoint;
    @Override
    public void runOpMode() throws InterruptedException {
        // initialize robotMovement
        // initialize pinpoint
        waitForStart();
        int targetVal = 200;
        while(pinpoint.getPosX(DistanceUnit.MM) < targetVal) {
            robotMovement.moveStraightForward(.5);
        }
        robotMovement.stopMovement();

        runTime.reset();
        while(runTime.seconds() < 10){
            //run shooter
        }
    }
}
