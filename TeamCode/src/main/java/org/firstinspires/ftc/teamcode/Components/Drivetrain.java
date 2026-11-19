package org.firstinspires.ftc.teamcode.Components;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.tools.Point;

public class Drivetrain {

    public DcMotorEx TL;
    public DcMotorEx TR;
    public DcMotorEx BL;
    public DcMotorEx BR;

    Gamepad gamepad;

    public Drivetrain(HardwareMap hw, Gamepad gm){
        TL = hw.get(DcMotorEx.class, "topLeftMotor");
        TR = hw.get(DcMotorEx.class, "topRightMotor");
        BL = hw.get(DcMotorEx.class, "bottomLeftMotor");
        BR = hw.get(DcMotorEx.class, "bottomRightMotor");

        gamepad = gm;

        TL.setDirection(DcMotorSimple.Direction.REVERSE);
        BL.setDirection(DcMotorSimple.Direction.REVERSE);

        TR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        TL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void updateTeleop(double heading)
    {
        double xt = gamepad.left_stick_x;
        double yt = -gamepad.left_stick_y;
        double rx = gamepad.right_stick_x;

        double x = (xt * Math.cos(Math.toRadians(heading)) - (yt * Math.sin(Math.toRadians(heading))));
        double y = (xt * Math.sin(Math.toRadians(heading)) + (yt * Math.cos(Math.toRadians(heading))));

        double topLeftPower = y+x+rx;
        double topRightPower = y-x-rx;
        double bottomLeftPower = y-x+rx;
        double bottomRightPower = y+x-rx;


        double max = Math.max(Math.abs(topLeftPower), Math.abs(topRightPower));
        max = Math.max(max, Math.abs(bottomLeftPower));
        max = Math.max(max, Math.abs(bottomRightPower));

        if (max > 1.0) {
            topLeftPower  /= max;
            topRightPower /= max;
            bottomRightPower  /= max;
            bottomLeftPower  /= max;
        }

        TR.setPower(topRightPower);
        TL.setPower(topLeftPower);
        BR.setPower(bottomRightPower);
        BL.setPower(bottomLeftPower);

    }

    public double Xmov2;
    public double Ymov2;

    public void updateAuto(Point spot , double theta) {

        Xmov2 = (spot.x * Math.cos(Math.toRadians(theta)) - (spot.y * Math.sin(Math.toRadians(theta))));
        Ymov2 = (spot.x * Math.sin(Math.toRadians(theta)) + (spot.y * Math.cos(Math.toRadians(theta))));

        double leftFrontPower = Ymov2 + Xmov2 + spot.theta;
        double rightFrontPower = Ymov2 - Xmov2 - spot.theta;
        double leftBackPower = Ymov2 - Xmov2 + spot.theta;
        double rightBackPower = Ymov2 + Xmov2 - spot.theta;


        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower  /= max;
            rightFrontPower /= max;
            leftBackPower  /= max;
            rightBackPower  /= max;
        }


        TL.setPower(leftFrontPower * 0.9);
        TR.setPower(rightFrontPower * 0.9);
        BL.setPower(leftBackPower * 0.9);
        BR.setPower(rightBackPower * 0.9);
    }

}
