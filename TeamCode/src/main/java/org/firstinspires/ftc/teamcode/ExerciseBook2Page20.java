package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp()
public class ExerciseBook2Page20 extends OpMode {

  @Override
    public void init(){
  }

  @Override
    public void loop(){

      // boolean  gamepad1b = false; daca atribui variabilei gamepad1b valoarea 0 (fals) atunci butonul va fi permanent neapasat
      telemetry.addData("Button B" , gamepad1.b); // este suficient sa transmiti butonul gamepad1b in driver hub ptr a verifica
                                                         // daca este apasat sau nu. // trb un punct dupa gamepad1 neaparat.
  }

}
