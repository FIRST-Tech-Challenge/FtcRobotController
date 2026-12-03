package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.RoRobot;

public class Shooter {
    ///////////////////////////////////
    /// my parent
    ///////////////////////////////////
    public RoRobot robot = null;

    ///////////////////////////////////
    /// hardware I manage
    ///////////////////////////////////

    // Hood
    Servo hood;

    // Flywheel Motors
    public DcMotorEx topShooter = null;
    public DcMotorEx bottomShooter = null;

    ///////////////////////////////////
    /// hardware I use but don't manage
    ///////////////////////////////////
    private Spindexer spindexer = null;


    ///////////////////////////////////
    /// state and control variables
    ///////////////////////////////////

    //TBH variables
    static final double TBH_GAIN = 0.0001;
    public double TBHpower = 1;
    public double TBHerror;
    public double shooterPower = 1;
    public double targetVelocity = 0;

    ///////////////////////////////////
    /// CONSTANTS
    ///////////////////////////////////
    static final double MAX_HOOD_POS = 0.8;// Maximum rotational position
    static final double MIN_HOOD_POS = 0.4;// Minimum rotational position
    public final double SHOOTING_VELOCITY = 1700;//USED TO BE 1700
    public final double PASSING_VELOCITY = 1500;//subject to change

    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////

    ///////////////////////////////////
    /// Constructor -- how I am initialized
    ///////////////////////////////////
    public Shooter(RoRobot myRobot, Spindexer mySpindexer){
        robot = myRobot;
        spindexer = mySpindexer;

        // get servos and motors; and initialize them

        // Hood
        hood = robot.hardwareMap.get(Servo.class, "Hood");

        // Flywheel Motors
        topShooter = getAndInitShooterMotor(robot.hardwareMap,"topShooter", false);
        bottomShooter = getAndInitShooterMotor(robot.hardwareMap,"bottomShooter", true);
    }

    ////////////////////////////////////
    // INITIALIZATION SUPPORT
    ////////////////////////////////////

    /*********************
     * getAndInitShooterMotor
     * - retrieve and initialization a shooter motor
     * .
     * Inputs:
     * hardwareMap - hardwareMap from the parent opMode
     * name - name for the motor in the hardware map
     * reverse - is the motor reversed?
     * .
     * Note: both shooter motors are initialized in the same way
     *********************/
    private DcMotorEx getAndInitShooterMotor(HardwareMap hardwareMap, String name, boolean reverse) {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);
        motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        if (reverse) {
            motor.setDirection(DcMotorEx.Direction.REVERSE);
        } else {
            motor.setDirection(DcMotorEx.Direction.FORWARD);
        }
        return motor;
    }

    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////

    ////////////////////////////////////
    // FLYWHEEL SETTINGS
    ////////////////////////////////////

    /*********************
     * setPower
     * - set the power to both flywheel motors
     * .
     * Inputs:
     * power - motor power
     * .
     * Note: this is private because high level calls should either turn
     * the shooter off or set a target speed; they shouldn't directly
     * mess with the flywheel motor power setting.
     *********************/
    private void setPower(double power) {
        topShooter.setPower(power);
        bottomShooter.setPower(power);
    }

    /*********************
     * Off
     * - turn the flywheel motors off
     *********************/
    public void off() {
        setPower(0);
    }

    /*********************
     * getVelocity
     * - return the flywheel velocity
     *********************/
    public double getVelocity() {
        return topShooter.getVelocity();
    }



    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////

    ////////////////////////////////////
    // HOOD SETTINGS
    ////////////////////////////////////

    public void hoodPosition(double hoodPos) {
        hood.setPosition(hoodPos);
    }



    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////

    ////////////////////////////////////
    // SHOOTING
    ////////////////////////////////////

    /*********************
     * Shoot
     * - wait for speed to stabilize, then shoot
     *********************/
    public void shoot(){
        isSpeedStable ();
        spindexer.toNextPosition();
    }

    public void shootWhileTrigger(){
        while(robot.opMode.opModeIsActive() && robot.opMode.gamepad1.right_trigger > 0.5){
            if(isSpeedStable ()){
                spindexer.toNextPosition(true);
                double endTime = robot.runtime.seconds() + 0.5;
                while (robot.runtime.seconds() < endTime){
                    updateShooterPower();

                }
            }
        }
    }

    public boolean isSpeedStable (boolean requireTrigger){
        int counter = 0;
        double powerSum = 0.0;
        double timeout = robot.runtime.seconds() + 10.0;

        while(robot.opMode.opModeIsActive() && robot.runtime.seconds() <= timeout) {
            double currentError = updateShooterPower();
            robot.opMode.telemetry.addData("Shooter error", "%5.2f", currentError);
            robot.opMode.telemetry.update();
            if (requireTrigger && robot.opMode.gamepad1.right_trigger < 0.5) break;
            if (Math.abs(currentError) <= 50 ){
                counter += 1;
                powerSum += shooterPower;
            }
            else{
                counter = 0 ;
                powerSum = 0;
            }
            if (counter > 100 ){
                shooterPower = powerSum/counter;
                setPower(shooterPower);
                return true;
            }
        }
        return false;
    }
    public boolean isSpeedStable () {
        return isSpeedStable(false);
    }

    public void setTargetVelocity(double newTargetVelocity) {
        targetVelocity = newTargetVelocity;
    }
    public void selectShooting() {
        hoodPosition(MIN_HOOD_POS);
        setTargetVelocity(SHOOTING_VELOCITY);
    }
    public void selectPassing() {
        hoodPosition(MAX_HOOD_POS);
        setTargetVelocity(PASSING_VELOCITY);
    }

    public double updateShooterPower(){
        double currentVelocity = getVelocity();
        double newError = currentVelocity - targetVelocity;
        double delta = TBH_GAIN * newError;
        shooterPower -= delta;
        shooterPower = Range.clip(shooterPower, 0.5, 1.0);
        if (Math.signum(newError) != Math.signum(TBHerror)) {
            shooterPower = (shooterPower + TBHpower)/2.00;
            TBHpower = shooterPower;
            TBHerror = newError;
        }
        setPower(shooterPower);
        return newError;
    }


}
