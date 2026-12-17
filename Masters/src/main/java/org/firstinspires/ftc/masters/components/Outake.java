package org.firstinspires.ftc.masters.components;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
public class Outake {

    Init init;
    private ElapsedTime catapultTimer = new ElapsedTime();
    private boolean catapultActive = false;

    double motorPower= 0;

    public Outake(Init init) {
        this.init= init;
    }

    public void outakeUp() {

        init.getShootMotorA().setPower(1);
        init.getShootMotorB().setPower(1);
    }
    //    public void outakeDown() {
//
//        init.getShootMotorA().setPower(-1);
//        init.getShootMotorB().setPower(-1);
//    }
    public void outakeOff() {

        init.getShootMotorA().setPower(0.0);
        init.getShootMotorB().setPower(0.0);
    }
//    public void outakeHold() {
//        init.getShootMotorA().setPower(-1);
//        init.getShootMotorB().setPower(-1);
//    }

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
    public void down() {
        catapultTimer.reset();
        if (catapultTimer.milliseconds() < 300) {
            init.getShootMotorA().setPower(1.00);
            init.getShootMotorB().setPower(1.00);
        } else {
            init.getShootMotorA().setPower(0.0);
            init.getShootMotorB().setPower(0.0);
        }
    }
    public void hold() {
        init.getShootMotorA().setPower(0.0);
        init.getShootMotorB().setPower(0.0);
    }

    public void  update(Telemetry telemetry) {


        telemetry.addData(" motA pos: ", init.getShootMotorA().getCurrentPosition());
        telemetry.addData(" motB pos: ", init.getShootMotorB().getCurrentPosition());
        telemetry.update();



//        if (Objects.equals(mode, "launch")) {
//            outakeOn();
//            if (!init.getShootAmoter().isBusy()) {
//                init.getShootAmoter().setPower(0.0);
//            }
//            if (!init.getShootBmoter().isBusy()) {
//                init.getShootBmoter().setPower(0.0);
//            }
//            if (isInLaunchPos()) {
//                outakeOff();
//                mode = "reset";
//            }

//        if (Objects.equals(mode, "reset")) {
//            if (!init.getShootAmoter().isBusy()) {
//                init.getShootAmoter().setPower(0.0);
//            }
//            if (!init.getShootBmoter().isBusy()) {
//                init.getShootBmoter().setPower(0.0);
//            }
//            if (isInResetPos()) {
//                mode = "off";
//            }
//        }
    }

//    private void setPIDFCoefficients(DcMotorEx motor, PIDFCoefficients coefficients) {
//        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(
//                coefficients.p, coefficients.i, coefficients.d, coefficients.f * 12 / batteryVoltageSensor.getVoltage()
//        ));
//    }
}