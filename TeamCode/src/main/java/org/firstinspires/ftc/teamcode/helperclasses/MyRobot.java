package org.firstinspires.ftc.teamcode.helperclasses;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class MyRobot {

    GoBildaPinpointDriver pinpoint;

    DcMotor leftBack,leftFront,rightBack,rightFront,intake, secondIntake,launcher;

    public void init(HardwareMap hardwareMap) {

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class,"pinpoint");
        leftBack = hardwareMap.get(DcMotor.class,"leftBack");
        leftFront = hardwareMap.get(DcMotor.class,"leftFront");
        rightBack = hardwareMap.get(DcMotor.class,"rightBack");
        rightFront = hardwareMap.get(DcMotor.class,"rightFront");
        intake = hardwareMap.get(DcMotor.class,"intake");
        secondIntake = hardwareMap.get(DcMotor.class,"topLoad");
        launcher = hardwareMap.get(DcMotor.class,"launcher");

        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);

        pinpoint.setOffsets(-80,-80, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);

        pinpoint.resetPosAndIMU();
        Pose2D startingPosition =  new Pose2D(DistanceUnit.MM,0,0, AngleUnit.DEGREES, 0);
        pinpoint.setPosition(startingPosition);

        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        secondIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        secondIntake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        secondIntake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);



    }

    public void setPower(double power) {
        leftBack.setPower(power);
        leftFront.setPower(power);
        rightBack.setPower(power);
        rightFront.setPower(power);
    }

    public void moveStraightForward(double power){
        leftBack.setPower(power);
        leftFront.setPower(power);
        rightBack.setPower(power);
        rightFront.setPower(power);
    }

    public void moveStraightBackward(double power){
        leftBack.setPower(-1 * power);
        leftFront.setPower(-1 * power);
        rightBack.setPower(-1 * power);
        rightFront.setPower(-1 * power);
    }

    public void strafeLeft(double power){
        leftBack.setPower(power);
        leftFront.setPower(-1 * power);
        rightBack.setPower(-1 * power);
        rightFront.setPower(power);
    }

    public void strafeRight(double power){
        leftBack.setPower(-1 * power);
        leftFront.setPower(power);
        rightBack.setPower(power);
        rightFront.setPower(-1 * power);
    }

    public void diagonalForwardLeft(double power){
        leftBack.setPower(power);
        leftFront.setPower(0);
        rightBack.setPower(0);
        rightFront.setPower(power);
    }

    public void diagonalForwardRight(double power){
        leftBack.setPower(0);
        leftFront.setPower(power);
        rightBack.setPower(power);
        rightFront.setPower(0);
    }

    public void diagonalBackwardLeft(double power){
        leftBack.setPower(0);
        leftFront.setPower(-1 * power);
        rightBack.setPower(-1 * power);
        rightFront.setPower(0);
    }

    public void diagonalBackwardRight(double power){
        leftBack.setPower(-1 * power);
        leftFront.setPower(0);
        rightBack.setPower(0);
        rightFront.setPower(-1 * power);
    }

    public void turnLeft(double power){
        leftBack.setPower(-1 * power);
        leftFront.setPower(-1 * power);
        rightBack.setPower(power);
        rightFront.setPower(power);
    }

    public void turnRight(double power){
        leftBack.setPower(power);
        leftFront.setPower(power);
        rightBack.setPower(-1 * power);
        rightFront.setPower(-1 *power);
    }


    public void stopMovement(){
        leftBack.setPower(0);
        leftFront.setPower(0);
        rightBack.setPower(0);
        rightFront.setPower(0);
    }

    public Pose2D getPosition() {
        pinpoint.update();
        Pose2D position = pinpoint.getPosition();
        return position;
    }

    public void pauseForSeconds(double x, ElapsedTime loop) {
        if (x == 0) {
            return; //there is no delay required
        }

        loop.reset();
        while (loop.seconds() < x) {
            //waiting for ball to be launched
        }
    }

}
