package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.RoRobot.DriveParameters;

@Autonomous(name = "Red Shooter 1", group = "auto")
public class AutoRedShooter1 extends LinearOpMode {
 public RoRobot robot = new RoRobot();
    
    @Override
    public void runOpMode() throws InterruptedException {
        robot.initializeAuto(hardwareMap, (LinearOpMode)this);

        DriveParameters slowForward = robot.getDriveParametersForSlowForward();
        DriveParameters mediumForward = robot.getDriveParametersForMediumForward();
        DriveParameters fastForward = robot.getDriveParametersForFastForward();
        
        robot.setRed();

        
        while (opModeInInit()) {
            robot.updatePose();
            robot.reportPositionData();
        }
        
        waitForStart();
        double start_time = getRuntime();

        
        robot.flywheelSetPower(0.53);
        
        robot.setBrakes();
        
        robot.strafeToPoseAndStopD(20.4,12.1,56, mediumForward);
        
        while (opModeIsActive() && getRuntime() < start_time + 5) {
            double flywheel_velocity = robot.flywheel.getVelocity();
            telemetry.addData("Flywheel Velocity:", flywheel_velocity);
            telemetry.update();
        }
        
        
        robot.autoFireSequence();
        sleep(1400-750);
        robot.autoFireSequence();
        sleep(1400-750);
        robot.autoFireSequence();
        sleep(1400-750);
        robot.autoFireSequence();
        
        robot.strafeToPoseAndStopD(20.4,0.0,54, mediumForward);
        
        
        //sleep(10000);

    }
}
