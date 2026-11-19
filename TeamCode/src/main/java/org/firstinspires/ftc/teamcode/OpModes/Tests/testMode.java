package org.firstinspires.ftc.teamcode.OpModes.Tests;

// Hello

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Components.Drivetrain;
import org.firstinspires.ftc.teamcode.Components.Odometry;

@TeleOp(name= "testOdo")
public class testMode extends OpMode {

    Drivetrain drivetrain;
    Odometry odometry;

    @Override
    public void init() {
        drivetrain = new Drivetrain(hardwareMap, gamepad1);
        odometry = new Odometry(hardwareMap);
    }

    @Override
    public void loop() {
        odometry.update();
        drivetrain.updateTeleop(0);

        telemetry.addData("X", odometry.curX);
        telemetry.addData("Y", odometry.curY);
        telemetry.addData("Theta", odometry.cur0);
    }
}
