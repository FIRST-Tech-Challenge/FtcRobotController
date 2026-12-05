package org.firstinspires.ftc.teamcode.OpModes.Tests;

// Hello

import android.media.tv.TvView;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Components.Drivetrain;
import org.firstinspires.ftc.teamcode.Components.Intake;
import org.firstinspires.ftc.teamcode.Components.Odometry;
import org.firstinspires.ftc.teamcode.Components.Outtake;

@TeleOp(name= "testOdo")
public class testMode extends OpMode {

    Drivetrain drivetrain;
    Odometry odometry;
//    Intake intake;
//    Outtake out;

    @Override
    public void init() {
        drivetrain = new Drivetrain(hardwareMap, gamepad1);
        odometry = new Odometry(hardwareMap);
//        intake = new Intake(hardwareMap, gamepad1);
//        out = new Outtake(hardwareMap, gamepad1);
    }

    @Override
    public void loop() {
        odometry.update();
//        intake.update();
        drivetrain.updateTeleop(0);
//        out.update();

        telemetry.addData("X", odometry.curX);
        telemetry.addData("Y", odometry.curY);
        telemetry.addData("Theta", odometry.cur0);

        telemetry.addData("rightOdo",odometry.Cn1);
        telemetry.addData("leftOdo",odometry.Cn2);
        telemetry.addData("backOdo", odometry.Cn3);
    }
}
