package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
@Autonomous(name="autoAim", group="Linear OpMode")
public class autoAim extends LinearOpMode {
    private DcMotor shooter;
    private DcMotor turret;
    private Servo hood;
    @Override
    public void runOpMode() throws InterruptedException {
        shooter =  hardwareMap.get(DcMotor.class, "shooter");
        turret =  hardwareMap.get(DcMotor.class, "turret");
        hood = hardwareMap.get(Servo.class, "hood");
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        waitForStart();
        while (opModeIsActive()) {

        }
    }

}
