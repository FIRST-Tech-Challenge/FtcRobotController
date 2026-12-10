package org.firstinspires.ftc.teamcode.autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name="Robot: April Tag Red", group="Robot")
public class New_Autonomous_Secondary_By_Distance_Red extends AutonomousFunctions {
    @Override
    public void runOpMode() {
        initialize_hardware();
        waitForStart();
        //Set team color to red or blue. This will be used to look for right April tags.
        setTeamColor("red");
        shootForAprilTag(10);
        driveByDistance(18, 0);
        driveByDistance(0, 48);
    }
}
