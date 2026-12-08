package org.firstinspires.ftc.teamcode.Mechanism;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class FlowerMechanism {
    private Servo flower;
    public boolean isActive = false;
    public FlowerMechanism(@NonNull HardwareMap hardwareMap){
        flower = hardwareMap.get(Servo.class, "flower");
        }

    public void deploy(){
        flower.setPosition(0.5);
    }
    public void undeploy(){
        flower.setPosition(0);
    }
}
