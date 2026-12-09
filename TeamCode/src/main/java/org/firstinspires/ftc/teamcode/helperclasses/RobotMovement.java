package org.firstinspires.ftc.teamcode.helperclasses;

import com.qualcomm.robotcore.hardware.DcMotor;

public class RobotMovement {

    private DcMotor backLeft,frontLeft,backRight,frontRight;


    public RobotMovement(){
    }

    public RobotMovement(DcMotor backLeft, DcMotor backRight, DcMotor frontLeft, DcMotor frontRight){
        this.backLeft = backLeft;
        this.backRight = backRight;
        this.frontLeft = frontLeft;
        this.frontRight = frontRight;
        //Left side is normal backwards, we are making it operate like normal forward.
        this.backLeft.setDirection(DcMotor.Direction.REVERSE);
        this.frontLeft.setDirection(DcMotor.Direction.REVERSE);
        this.backRight.setDirection(DcMotor.Direction.FORWARD);
        this.frontRight.setDirection(DcMotor.Direction.FORWARD);
        //We are setting to brake because we want the robot to hold in place when hit by a robot
        //The other option is float, which just lets friction to do the work
        this.backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this.frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this.backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this.frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

    }

    public void moveStraightEncoder(double power, double targetVal, double currentVal){
        if(currentVal < targetVal){
            moveStraightForward(power);
        }
        else{
            stopMovement();
        }
    }


    public void moveStraightForward(double power){
        backLeft.setPower(power);
        frontLeft.setPower(power);
        backRight.setPower(power);
        frontRight.setPower(power);
    }

    public void moveStraightBackward(double power){
        backLeft.setPower(-1 * power);
        frontLeft.setPower(-1 * power);
        backRight.setPower(-1 * power);
        frontRight.setPower(-1 * power);
    }

    public void strafeLeft(double power){
        backLeft.setPower(power);
        frontLeft.setPower(-1 * power);
        backRight.setPower(-1 * power);
        frontRight.setPower(power);
    }

    public void strafeRight(double power){
        backLeft.setPower(-1 * power);
        frontLeft.setPower(power);
        backRight.setPower(power);
        frontRight.setPower(-1 * power);
    }

    public void diagonalForwardLeft(double power){
        backLeft.setPower(power);
        frontLeft.setPower(0);
        backRight.setPower(0);
        frontRight.setPower(power);
    }

    public void diagonalForwardRight(double power){
        backLeft.setPower(0);
        frontLeft.setPower(power);
        backRight.setPower(power);
        frontRight.setPower(0);
    }

    public void diagonalBackwardLeft(double power){
        backLeft.setPower(0);
        frontLeft.setPower(-1 * power);
        backRight.setPower(-1 * power);
        frontRight.setPower(0);
    }

    public void diagonalBackwardRight(double power){
        backLeft.setPower(-1 * power);
        frontLeft.setPower(0);
        backRight.setPower(0);
        frontRight.setPower(-1 * power);
    }

    public void turnLeft(double power){
        backLeft.setPower(-1 * power);
        frontLeft.setPower(-1 * power);
        backRight.setPower(power);
        frontRight.setPower(power);
    }

    public void turnRight(double power){
        backLeft.setPower(power);
        frontLeft.setPower(power);
        backRight.setPower(-1 * power);
        frontRight.setPower(-1 *power);
    }


    public void stopMovement(){
        backLeft.setPower(0);
        frontLeft.setPower(0);
        backRight.setPower(0);
        frontRight.setPower(0);
    }

    public void testBackLeft(double power) {
        backLeft.setPower(power);
    }

    public void testBackRight(double power) {
        backRight.setPower(power);
    }

    public void testFrontLeft(double power) {
        frontLeft.setPower(power);
    }

    public void testFrontRight(double power) {
        frontRight.setPower(power);
    }
}
