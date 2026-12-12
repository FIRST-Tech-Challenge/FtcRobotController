package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class ExerciseBook3page20 extends OpMode {

 @Override
    public void init(){
 }

@Override
    public void loop(){
     double DifferenceBothSticks = gamepad1.left_stick_y - gamepad1.right_stick_y; // diferenta valorilor dintre maneta stanga si maneta dreapta de pe joystick (fix in ordinea asta dupa cerinta exercitiului.
     telemetry.addData("Difference Both Sticks with the same direction",DifferenceBothSticks); // afisam in driver hub variabila respectiva.
}









}
