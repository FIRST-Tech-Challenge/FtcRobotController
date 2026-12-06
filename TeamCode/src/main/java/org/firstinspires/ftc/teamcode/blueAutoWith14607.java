//This is for red
package org.firstinspires.ftc.teamcode;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.qualcomm.robotcore.hardware.PwmControl;

@Autonomous(name="blueAutoWith14607", group="blueAutoWith14607")

public class blueAutoWith14607 extends LinearOpMode {
    private DcMotor intake;
    private DcMotorEx spinner;
    private ServoImplEx launcherBackplate, flower0, flower1;
    private CRServoImplEx transfer0, transfer1, transfer2, launcher0, launcher1;
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();


    private final Pose start = poseFactory.of(119.0712, 9.3465, 90);
    private final Pose point1 = poseFactory.of(106.2699, 25.4241, 123);
    private final Pose point2Start = poseFactory.of(106.2699, 25.4241, 123);
    private final Pose point2 = poseFactory.of(94.3879, 13.841, 90);
    private final Pose point2Control1 = poseFactory.of(96.8909, 34.8172, 0);
    private final Pose point3Start = poseFactory.of(94.3879, 13.841, 90);
    private final Pose point3 = poseFactory.of(106.3305, 25.4371, 123);
    private final Pose point3Control1 = poseFactory.of(97.0156, 35.0077, 0);
    private final Pose point4Start = poseFactory.of(106.3305, 25.4371, 123);
    private final Pose point4 = poseFactory.of(128.4682, 24.0159, 180);

    public Path startToLaunch1() {
        return line(start, point1).linear(start, point1);
    }
    public Path launch1ToFlower1() {
        return curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }
    public Path flower1ToLaunch1() {
        return curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }
    public Path launch1ToPark() {
        return line(point4Start, point4).linear(point4Start, point4);
    }


    private Command shoot() {
        return sequential(
                instant(()->{spinner.setVelocity(3300/60.0*28);}),

                waitMs(1000),

                instant(()-> {
                    launcher0.setPower(-1);
                    launcher1.setPower(1);
                    transfer0.setPower(1);
                    transfer1.setPower(1);
                    transfer2.setPower(1);}),

                waitMs(3500),

                instant(()->{
                    launcher0.setPower(0);
                    launcher1.setPower(0);
                    transfer0.setPower(0);
                    transfer1.setPower(0);
                    transfer2.setPower(0);
                    spinner.setVelocity(0);})
        );
    }

    private Command flowerArmUp(){
        return sequential(
                instant(()->{
                    flower0.setPosition(0);
                    flower1.setPosition(1);
                })
        );
    }
    private Command flowerArmDown(){
        return sequential(
                instant(()->{
                    flower0.setPosition(0.3);
                    flower1.setPosition(0.7);
                })
        );
    }

    private Command intakeBalls() {
        return sequential(
                instant(()-> {
                    intake.setPower(1);
                    launcher0.setPower(1);
                    launcher1.setPower(-1);
                    transfer0.setPower(1);
                    transfer1.setPower(1);
                    transfer2.setPower(1);}),

                waitMs(3000),

                instant(()->{
                    launcher0.setPower(0);
                    launcher1.setPower(0);
                    transfer0.setPower(0);
                    transfer1.setPower(0);
                    transfer2.setPower(0);})
        );
    }

    private Command autoRoutine() {
        return sequential(
                follow(follower, startToLaunch1()),
                shoot(),
                flowerArmDown(),
                follow(follower,launch1ToFlower1()),
                intakeBalls(),
                follow(follower,flower1ToLaunch1()),
                flowerArmUp(),
                shoot(),
                follow(follower,launch1ToPark())
        );
    }


    public void runOpMode() {
        spinner = hardwareMap.get(DcMotorEx.class, "spinner");
        intake = hardwareMap.get(DcMotor.class, "intake");
        spinner.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotor.Direction.FORWARD);
        spinner.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        launcherBackplate = hardwareMap.get(ServoImplEx.class, "launcher");
        flower0 = hardwareMap.get(ServoImplEx.class, "flower0");
        flower1 = hardwareMap.get(ServoImplEx.class, "flower1");
        launcherBackplate.setPwmRange(new PwmControl.PwmRange(500, 2500));
        flower0.setPwmRange(new PwmControl.PwmRange(500,2500));
        flower1.setPwmRange(new PwmControl.PwmRange(500,2500));

        transfer0 = hardwareMap.get(CRServoImplEx.class,"transfer0");
        transfer1 = hardwareMap.get(CRServoImplEx.class,"transfer1");
        transfer2 = hardwareMap.get(CRServoImplEx.class,"transfer2");
        launcher0 = hardwareMap.get(CRServoImplEx.class,"launcher0");
        launcher1 = hardwareMap.get(CRServoImplEx.class,"launcher1");
        transfer0.setPwmRange(new PwmControl.PwmRange(500, 2500));
        transfer1.setPwmRange(new PwmControl.PwmRange(500, 2500));
        transfer2.setPwmRange(new PwmControl.PwmRange(500, 2500));
        launcher0.setPwmRange(new PwmControl.PwmRange(500, 2500));
        launcher1.setPwmRange(new PwmControl.PwmRange(500, 2500));

        double spinnerP = 18, spinnerI = 0, spinnerD = 0, spinnerF = 14;
        PIDFCoefficients pidfSpinner = new PIDFCoefficients(spinnerP, spinnerI, spinnerD, spinnerF);
        spinner.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfSpinner);

        launcherBackplate.setPosition(0.53);
        flower0.setPosition(0);
        flower1.setPosition(1);

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        waitForStart();

        if (opModeIsActive()){
            sleep(10000);
            follower.setPose(start);
            schedule(autoRoutine());
            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();
            }
        }
        pedroPathingPosition.autoFinal=follower.pose();
    }

}
