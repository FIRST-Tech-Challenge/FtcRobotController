package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp()
public class ExerciseBook1page20 extends OpMode {

    @Override
   public void init() {
    }

    @Override
   public void loop() {
        telemetry.addData("Right Stick",gamepad1.right_stick_x);
        telemetry.addData("Right Stick",gamepad1.right_stick_y);
   }

}
