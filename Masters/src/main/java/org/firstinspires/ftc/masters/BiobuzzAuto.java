package org.firstinspires.ftc.masters;

import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.pedropathing.follower.Follower;
import com.pedropathing.util.Timer;
import org.firstinspires.ftc.masters.components.Outake;
import org.firstinspires.ftc.masters.components.Init;
import org.firstinspires.ftc.masters.pedroPathing.Constants;


@Autonomous(name="shoot first")
public class BiobuzzAuto extends OpMode {
    //Set init
    Init init;
    //Set outake
    Outake outake;
    //Create follower
    private Follower follower;
    //Create timers
    private Timer pathTimer, opmodeTimer, launchTimer;
    //Create PathState enumerator
    public enum PathState {
        //START POSITION_END POSITION
        //DRIVE
        //SHOOT
        DRIVE_STARTPOS_SHOOT_POS,
        SHOOT_PRELOAD,
        CATAPULT_DOWN,
        DRIVE_SHOOTPOS_PARKING_POS_1,
        DRIVE_PARKING_POS_1_PARKING_POS_2
    }
    PathState pathState;

    private final Pose startPose = new Pose(57.5, 5.6, Math.toRadians(90));
    private final Pose shootPose = new Pose(57.5, 5.6, Math.toRadians(90));
    private final Pose parkingPose1 = new Pose(21.34, 47.98, Math.toRadians(90));
    private final Pose parkingPose2 = new Pose(13.87, 95.54, Math.toRadians(90));

    private PathChain startPos_EndPos, shootPos_ParkingPos1, parkingPos1_ParkingPos2;

    public void buildPath() {
        startPos_EndPos = follower.pathBuilder()
                .addPath(new BezierLine(startPose, shootPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), shootPose.getHeading())
                .build();
        shootPos_ParkingPos1 = follower.pathBuilder()
                .addPath(new BezierLine(shootPose, parkingPose1))
                .setLinearHeadingInterpolation(shootPose.getHeading(), parkingPose1.getHeading())
                .build();
        parkingPos1_ParkingPos2 = follower.pathBuilder()
                .addPath(new BezierLine(parkingPose1, parkingPose2))
                .setLinearHeadingInterpolation(parkingPose1.getHeading(), parkingPose2.getHeading())
                .build();

    }

    public void statePathUpdate() {
        switch (pathState) {

//            case DRIVE_STARTPOS_SHOOT_POS:
//                follower.followPath(startPos_EndPos, true);
//                setPathState(PathState.SHOOT_PRELOAD);
//                break;
            case SHOOT_PRELOAD:
                if (!follower.isBusy()) {
                    if (launchTimer==null){
                        outake.launch(1);
                        launchTimer= new Timer();
                    } else if (launchTimer.getElapsedTimeSeconds()>0.25) {
                        setPathState(PathState.CATAPULT_DOWN);
                        launchTimer=null;
                    }
                }
                break;
            case CATAPULT_DOWN:
                if (launchTimer==null){
                    init.getShootMotorA().setPower(1.00);
                    init.getShootMotorB().setPower(1.00);
                    launchTimer= new Timer();
                } else if (launchTimer.getElapsedTimeSeconds()>1.5) {
                    init.getShootMotorA().setPower(0.0);
                    init.getShootMotorB().setPower(0.0);
                    launchTimer=null;
                    setPathState(PathState.DRIVE_SHOOTPOS_PARKING_POS_1);

                }


                break;

            case DRIVE_SHOOTPOS_PARKING_POS_1:
                follower.followPath(shootPos_ParkingPos1, true);
                setPathState(PathState.DRIVE_PARKING_POS_1_PARKING_POS_2);
                break;
            case DRIVE_PARKING_POS_1_PARKING_POS_2:
                if (!follower.isBusy()) {
                    follower.followPath(parkingPos1_ParkingPos2, false);
                }
                break;
            default:
                break;
        }
    }

    public void setPathState(PathState newState) {
        pathState = newState;
        pathTimer.resetTimer();
    }
    @Override
    public void init() {
        pathState = PathState.SHOOT_PRELOAD;
        pathTimer = new Timer();
        opmodeTimer = new Timer();
        follower = Constants.createFollower(hardwareMap);
        init = new Init(hardwareMap);
        outake = new Outake(init);

        buildPath();
        follower.setPose(startPose);
    }

    public void start() {
        opmodeTimer.resetTimer();
        setPathState(pathState);
    }
    @Override
    public void loop() {
        follower.update();
        statePathUpdate();
    }
}
