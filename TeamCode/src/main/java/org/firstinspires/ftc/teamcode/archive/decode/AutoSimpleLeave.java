package org.firstinspires.ftc.teamcode.archive.decode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.archive.decode.RoRobotDecode.DriveParameters;


// normal starting point at (33.4, 31.5, 90)

@Disabled

@Autonomous(name="SimpleLeave", group="auto", preselectTeleOp="Decode Teleop")
public class AutoSimpleLeave extends LinearOpMode {
    public RoRobotDecode robot = new RoRobotDecode();
    
    @Override
    public void runOpMode() throws InterruptedException {
        robot.initializeAuto(hardwareMap, (LinearOpMode)this);
        DriveParameters slowForward = robot.getDriveParametersForSlowForward();
        DriveParameters mediumForward = robot.getDriveParametersForMediumForward();
        DriveParameters fastForward = robot.getDriveParametersForFastForward();
        
        waitForStart();
        
        robot.setPoseD(0, 0, 0);
        
        robot.strafeToPoseAndStopD(-10,0,0, slowForward);
        
        sleep (1000);
        
    }
}
