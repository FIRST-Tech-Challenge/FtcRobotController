// Pose2D startingPosition= new Pose2D(DistanceUnit.MM,-1549.4, 1524, AngleUnit.RADIANS, 0);
// odo.setPosition(startingPosition);

package org.firstinspires.ftc.teamcode;

import java.util.List;
import java.util.ArrayList;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.State;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

// Remember to always reset clock @ end of specific state if you want timed events (unless you want to do more math)
@Autonomous
public class AutoModeR2 extends OpMode {

    private List<PathPoint> pathList;
    private ElapsedTime clock = new ElapsedTime();
    private State currentState;
    private MecanumDrive drive;
    private Localizer loc;
    private IntakeDriver intake;
    private TransferDriver transfer;
    private MotorSpeedController flywheel;
    private TurretDriver turret;
    private final int DELAY_TIME = 15; // delay for robot in seconds until we start to do tasks, ONLY used for AutoBD or AutoRD auto modes

    private enum State{
        TURNON,
        READPATH,
        STOP
    }

    @Override 
    public void init(){
        currentState = State.TURNON;
        pathList = PathPoint.addPathR2();
        loc = new Localizer(hardwareMap, "gbpoc");
        drive = new MecanumDrive(hardwareMap, loc);
        intake = new IntakeDriver(hardwareMap, "intake");
        transfer = new TransferDriver(hardwareMap, "transfer", "feed");
        turret = new TurretDriver(hardwareMap, "flywheel", "turretServo");
        telemetry.addData("Status", "Init OK");
        Pose2D startingPosition= new Pose2D(DistanceUnit.MM,-1549.4, 1524, AngleUnit.RADIANS, 0);
        odo.setPosition(startingPosition);
    }

    @Override
    public void init_loop() {

    }

    @Override
    public void start() {
        clock.reset();
    }

    public void loop(){
        loc.update();
        Pose2D currentLoc = loc.getPosition();
        telemetry.addData("State",currentState);
        int currX = (int)currentLoc.getX(DistanceUnit.MM);
        int currY = (int)currentLoc.getY(DistanceUnit.MM);
        int theta = (int)currentLoc.getHeading(AngleUnit.RADIANS);
        String position = String.format("x=%6d  y=%6d  r=%6d", currX, currY, theta);
        telemetry.addData("Position",position);
        if(currentState==State.TURNON){
            turret.resetTurretPos();
            transfer.collect();
            intake.run();
            if(clock.seconds() >= .5){
                turret.resetTurretPos();
                clock.reset();
                currentState = State.READPATH;
            }
        }
        if(currentState==State.READPATH){
            if(pathList.size() == 0){
                currentState=State.STOP;
            }else{
                PathPoint next = pathList.get(0);
                double nextX = next.giveX();
                double nextY = next.giveY();
                double nextH = next.giveH();
                double nextT = next.giveTimeLim();
                if(drive.moveTo(nextX, nextY, nextH) || clock.seconds()>nextT){
                    clock.reset();
                    pathList.remove(0);
                }
            }
        }
        if(currentState==State.STOP){
            intake.stop();
            transfer.off();
            turret.stopFlywheel();
        }
    }
}