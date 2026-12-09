package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.configuration.annotations.ServoType;

@Autonomous
public class TestTransfer extends OpMode {
    CRServo frontLeftLoad, backLeftLoad, frontRightLoad, backRightLoad;

    @Override
    public void init() {

        frontLeftLoad = hardwareMap.get(CRServo.class, "frontLeftLoad");
        backLeftLoad = hardwareMap.get(CRServo.class, "backLeftLoad");
        frontRightLoad = hardwareMap.get(CRServo.class, "frontRightLoad");
        backRightLoad = hardwareMap.get(CRServo.class, "backRightLoad");



    }

    @Override
    public void loop() {

        frontLeftLoad.setPower(10.0);



    }
}
