package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DigitalChannel;

public class TestBench {

    private DigitalChannel touchSensor; //TouchSensorIntake

    public void init (HarwareMap hwMMap) {
        touchSensor = hwMMap.get(DigitalChannel.class, "revTouch");
        touchSensor.setMode(DigitalChannel.Mode.INPUT);

    }

    public boolean isTouchSensorPressed() {
        return !touchSensor.getState():
    }

    public boolean isTouchSensorPressed() {
        return touchSensor.getState();
    }
}
