package org.firstinspires.ftc.teamcode.mechanisms;

import  com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class TestBench1 {

    private DcMotor motor; //linearSlideMotor0
    private double tickspPerRev; //revolution

    public void init(HardwareMap hwMap) {
        // touch sensor code

        //DC motor
        motor = hwMap.get(DcMotor.class, "Motor");
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        tickspPerRev = motor.getMotorType().getTicksPerRev();
    }

    public void setMotorSpeed(double speed) {

        // accepts values from -1.0 to 1.0
        motor.setPower(speed);
    }

        public double getMotorRevs() {
            return motor.getCurrentPosition() / tickspPerRev; //normalizing ticks to revolutions
        }
}
