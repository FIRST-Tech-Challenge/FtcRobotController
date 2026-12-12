package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class Exercise4BookPage20 extends OpMode {

    @Override
    public void init(){
    }

    @Override
    public void loop(){
        double sumoftriggers = gamepad1.left_trigger + gamepad1.right_trigger;
        telemetry.addData("Sum of Left and Right Trigger",sumoftriggers);
    }





}
