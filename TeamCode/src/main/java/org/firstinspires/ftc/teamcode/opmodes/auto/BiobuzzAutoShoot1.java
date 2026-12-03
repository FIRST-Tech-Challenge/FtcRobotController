package org.firstinspires.ftc.teamcode.opmodes.auto;

/*
Copyright 2026 FIRST Tech Challenge Team 24664

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and
associated documentation files (the "Software"), to deal in the Software without restriction,
including without limitation the rights to use, copy, modify, merge, publish, distribute,
sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all copies or substantial
portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT
NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
*/

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain.DriveParameters;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.RoRobot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Spindexer;

import com.qualcomm.robotcore.util.Range;


/**
 * This file contains a minimal example of a Linear "OpMode". An OpMode is a 'program' that runs
 * in either the autonomous or the TeleOp period of an FTC match. The names of OpModes appear on
 * the menu of the FTC Driver Station. When an selection is made from the menu, the corresponding
 * OpMode class is instantiated on the Robot Controller and executed.
 *
 * Remove the @Disabled annotation on the next line or two (if present) to add this OpMode to the
 * Driver Station OpMode list, or add a @Disabled annotation to prevent this OpMode from being
 * added to the Driver Station.
 */
@Autonomous

public class BiobuzzAutoShoot1 extends LinearOpMode {
    public RoRobot robot = null;
    public boolean isPassing = false;



    @Override
    public void runOpMode() {
        robot = new RoRobot(hardwareMap, (LinearOpMode)this);
        robot.initializeAuto();
        // convenient aliases (i.e., shorter names for the subsystems)
        Drivetrain drivetrain = robot.drivetrain;
        Shooter shooter = robot.shooter;
        Intake intake = robot.intake;
        Spindexer spindexer = robot.spindexer;

        DriveParameters slowForward = Drivetrain.getDriveParametersForSlowForward();
        DriveParameters mediumForward = Drivetrain.getDriveParametersForMediumForward();
        DriveParameters fastForward = Drivetrain.getDriveParametersForFastForward();
        DriveParameters turboForward = Drivetrain.getDriveParametersForTurbo();



        // the robot starting pos
        // for init test pos is 0,0,0
        drivetrain.setPoseD(-37.86, -62.77, 90);

        while (opModeInInit()) {

            drivetrain.updatePose();
            drivetrain.reportPositionData();
        }

        /////////
        //START//
        /////////

        waitForStart();

        drivetrain.brakingOn();

        //test for init test is forward 10in, turn 90 degrees, strafe right 5in
        //-29.588 -54.219, 44.075
        drivetrain.strafeToPoseAndStopD(-46.432,-54.219,90, mediumForward);
        drivetrain.turnToHeadingDAndStop(44.075,mediumForward);
        //robot.strafeToPoseAndStopD(15,15,0, mediumForward);
        for (int i=0; i<7; i++) {
            shooter.shoot();
        }

        shooter.off();
        intake.intakeBack(1);
        drivetrain.strafeToPoseAndStopD(-58,-54,90, mediumForward);
        drivetrain.strafeToPoseAndStopD(-60,-62,90, mediumForward);
        sleep(500);
        drivetrain.strafeToPoseAndStopD(-46,-54.219,90, mediumForward);
        drivetrain.strafeToPoseAndStopD(-60.432,-62.219,90, mediumForward);//goes back towards the corner
        drivetrain.strafeToPoseAndStopD(-46.432,-54.219,90, mediumForward);


        //drivetrain.strafeToPoseAndStopD(-58,-54.219,90, mediumForward);
        //drivetrain.strafeToPoseAndStopD(-46.432,-54.219,44.075, mediumForward);
        // (int i=0; i<7; i++) {
        //	shoot();
        //}

        //sleep(1000);
        //intake(0);
        intake.intakeBack(-1);

        drivetrain.turnToHeadingDAndStop(90,mediumForward);

        //-55.67, 24.249, 90, mediumForward
        drivetrain.strafeToPoseAndStopD(-55.67,24.249,90,mediumForward);
        // -60.797, -62.77, 90

        sleep(1000);

    }


}
