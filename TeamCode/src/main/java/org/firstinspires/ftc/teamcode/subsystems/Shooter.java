package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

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
    public DcMotor topShooter = null;
    public DcMotor bottomShooter = null;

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
    public double targetSpeed = 0;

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
    private DcMotor getAndInitShooterMotor(HardwareMap hardwareMap, String name, boolean reverse) {
        DcMotor motor = hardwareMap.get(DcMotor.class, name);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        if (reverse) {
            motor.setDirection(DcMotor.Direction.REVERSE);
        } else {
            motor.setDirection(DcMotor.Direction.FORWARD);
        }
        return motor;
    }

    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////////////

    ////////////////////////////////////
    // CONTROL SETTINGS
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

}
