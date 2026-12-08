package org.firstinspires.ftc.teamcode.OpModes.Teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Mechanism.FlowerMechanism;
import org.firstinspires.ftc.teamcode.Mechanism.Flywheel;
import org.firstinspires.ftc.teamcode.Mechanism.Intake;
import org.firstinspires.ftc.teamcode.Mechanism.Drivetrain;
import org.firstinspires.ftc.teamcode.Mechanism.Top;
@TeleOp(name="FullRobot", group="Teleop")
public class FullRobot extends OpMode  {
    private Drivetrain dt;
    private Intake i;
    private Top t;
    private Flywheel shooter;
    private boolean primed;
    private boolean runWheel;
    private FlowerMechanism flower;
    private double flywheelTarget;
    private ElapsedTime transferTimer = new ElapsedTime();
    private boolean transferring = false;

    @Override
    public void init()
    {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        //all telemtry we add that goes to the driver hub, now also goes to ftcdashboard.
        //when connected to the robot wifi go to 192.168.43.1:8080/dash
        //theres a few other caveats and features of ftcdashboard but i'd recommend sticking to the graph function
        //we also need to take advantage of ftc dashboard and automatically logging our results in a txt file
        dt = new Drivetrain(hardwareMap);
        i = new Intake(hardwareMap);
        t = new Top(hardwareMap);
        shooter = new Flywheel(hardwareMap);
        flower = new FlowerMechanism(hardwareMap);
        flower.undeploy();
        runWheel = false;
        flywheelTarget = 3750;
    }

    /* Controller Setup
     *
     * intake       - right trigger in
     *              - left trigger out
     *
     * transfer     - a to flippy floppy
     *
     * flywheel     - circle toggle on off
     *              - up and down arrow for flywheel power
     *
     */

    @Override
    public void loop()
    {
        dt.robotOrientedDrive(gamepad1.left_stick_y, -gamepad1.left_stick_x*2, -gamepad1.right_stick_x*0.8);

        if (gamepad1.right_trigger > 0.2)
            i.runIInTOut();
        else if (gamepad1.left_trigger > 0.2)
                i.runIOutTOut();
            else if (gamepad1.circle)
                    i.runIInTIn();
                else i.CEASEALLINTAKING();

        if(gamepad1.triangleWasPressed())
            flower.deploy();
        if (gamepad1.dpadUpWasPressed())
            flower.undeploy();

        if(gamepad1.crossWasPressed())
            runWheel = !runWheel;

        if(runWheel) {
            shooter.setFlywheelRPM(flywheelTarget);
            primed = shooter.getFlywheelRPM() >= flywheelTarget - 100;
        }else {
            shooter.flywheelMotor.setPower(0);
            shooter.resetFlywheelPID();
        }
        if(gamepad1.dpadUpWasPressed())
            flywheelTarget += 50;
        if(gamepad1.dpadDownWasPressed())
            flywheelTarget -= 50;

        telemetry.addData("Flywheel RPMS", shooter.getFlywheelRPM());
        telemetry.addData("Flywheel Position in ticks", shooter.getFlywheelPosition());
        telemetry.addData("Flywheel Target", flywheelTarget);
        telemetry.addData("Good to shoot?", primed);
        telemetry.addData("Output power", shooter.getMotorOutput());


        telemetry.addData("Drtivetrain", dt.toString());
    }

}

