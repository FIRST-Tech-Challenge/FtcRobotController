package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;


public class TestBench {

    private DigitalChannel touchSensor; //TouchSensorIntake

    public void init(HardwareMap hwMMap) {
        touchSensor = hwMMap.get(DigitalChannel.class, "touch_sensor");
        touchSensor.setMode(DigitalChannel.Mode.INPUT);
    }

    public boolean isTouchSensorPressed() {
        return !touchSensor.getState();
    }

    //public boolean isTouchSensorPressed() {
     //   return touchSensor.getState();

}

