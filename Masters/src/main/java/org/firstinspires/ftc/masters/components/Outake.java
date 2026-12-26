package org.firstinspires.ftc.masters.components;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
public class Outake {
    //Set init

    Init init;
    //Declare catapultTimer variable
    private ElapsedTime catapultTimer = new ElapsedTime();


    public Outake(Init init) {
        this.init= init;
    }

    //Set motor A/B powers
    public void outakeSetPower(double power) {

        init.getShootMotorA().setPower(power);
        init.getShootMotorB().setPower(power);
    }

    //Launching logic for auto
    public void launch(int balls) {
        catapultTimer.reset();
        if (catapultTimer.milliseconds() < 250) {
            if (balls == 1) {
                init.getShootMotorA().setPower(-1.00);
                init.getShootMotorB().setPower(-1.00);
            } //else if (balls == 2) {
//                init.getShootMotorA().setPower(-0.96);
//                init.getShootMotorB().setPower(-0.96);
//            } else if (balls == 3) {
//                init.getShootMotorA().setPower(-0.89);
//                init.getShootMotorB().setPower(-0.89);
//            } else if (balls == 4) {
//                init.getShootMotorA().setPower(-0.85);
//                init.getShootMotorB().setPower(-0.85);
//            }
        } else {
            init.getShootMotorA().setPower(0.0);
            init.getShootMotorB().setPower(0.0);
        }
    }
    //Catapult down for auto when we add more launching
    public void down() {
        catapultTimer.reset();
        if (catapultTimer.milliseconds() < 1500) {
            init.getShootMotorA().setPower(1.00);
            init.getShootMotorB().setPower(1.00);
        } else {
            init.getShootMotorA().setPower(0.0);
            init.getShootMotorB().setPower(0.0);
        }
    }

    public void  update(Telemetry telemetry) {

        telemetry.addData(" motA pos: ", init.getShootMotorA().getCurrentPosition());
        telemetry.addData(" motB pos: ", init.getShootMotorB().getCurrentPosition());
        telemetry.update();
    }
}