//This is for red
package org.firstinspires.ftc.teamcode;
import android.graphics.Color;
import android.util.Size;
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
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static java.lang.Math.tan;

import com.pedropathing.paths.Path;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.robot.Robot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Tuning;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagCanvasAnnotator;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessorImpl;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseRaw;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.vision.opencv.Circle;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ImageRegion;

import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.List;
import com.qualcomm.robotcore.hardware.PwmControl;
@Autonomous(name="RedAuto", group="RedAuto")

public class redAuto extends LinearOpMode {
    private DcMotor intake;
    private DcMotorEx spinner;
    private ServoImplEx launcherBackplate, flower0, flower1;
    private CRServoImplEx transfer0, transfer1, transfer2, launcher0, launcher1;
    private RevColorSensorV3 color0, color1;
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();


    private final Pose start = poseFactory.of(47, 9, 90);
    private final Pose point1 = poseFactory.of(37.1863, 11.0707, 60);
    private final Pose point2Start = poseFactory.of(37.1863, 11.0707, 60);
    private final Pose point2 = poseFactory.of(15.3396, 46.9443, 0);
    private final Pose point2Control1 = poseFactory.of(29.9617, 49.3294, 0);
    private final Pose point3Start = poseFactory.of(15.3396, 46.9443, 0);
    private final Pose point3 = poseFactory.of(33.6517, 122.5699, -60);
    private final Pose point3Control1 = poseFactory.of(45.6389, 44.3778, 0);
    private final Pose point3Control2 = poseFactory.of(20.5254, 89.2253, 0);
    private final Pose point4Start = poseFactory.of(33.6517, 122.5699, -60);
    private final Pose point4 = poseFactory.of(47.0956, 125.1628, 270);
    private final Pose point4Control1 = poseFactory.of(47.0659, 109.1072, 0);
    private final Pose point5Start = poseFactory.of(47.0956, 125.1628, 270);
    private final Pose point5 = poseFactory.of(33.8469, 122.6157, -60);
    private final Pose point5Control1 = poseFactory.of(47.1422, 109.5145, 0);
    private final Pose point6Start = poseFactory.of(33.8469, 122.6157, -60);
    private final Pose point6 = poseFactory.of(10.8745, 118.2816, 0);

    public Path startToLaunch1() {
        return line(start, point1).linear(start, point1);
        }
    public Path launch1ToFlower1() {
        return curve(point2Start, point2Control1, point2).linear(point2Start, point2);
        }
    public Path flower1ToLaunch2() {
        return curve(point3Start, point3Control1, point3Control2, point3).linear(point3Start, point3);
        }
    public Path launch2ToFlower2() {
        return curve(point4Start, point4Control1, point4).linear(point4Start, point4);
        }
    public Path flower2ToLaunch2() {
        return curve(point5Start, point5Control1, point5).linear(point5Start, point5);
        }
    public Path launch2ToPark() {
        return line(point6Start, point6).linear(point6Start, point6);
        }


    private Command shoot() {
        return sequential(
                instant(()->{spinner.setVelocity(3300/60.0*28);}),

                waitMs(500),

                instant(()-> {
                    launcher0.setPower(1);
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
                    flower0.setPosition(0.30);
                    flower1.setPosition(0.66);
                })
        );
    }

    private Command intakeBalls() {
        return sequential(
                instant(()-> {
                    intake.setPower(1);
                    launcher0.setPower(-1);
                    launcher1.setPower(-1);
                    transfer0.setPower(1);
                    transfer1.setPower(1);
                    transfer2.setPower(1);}),

                waitMs(4000),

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
                parallel(
                        follow(follower, launch1ToFlower1()),
                        sequential(
                                waitUntil(() -> follower.completion() > 0.7),
                                flowerArmDown()
                        )
                ),
                intakeBalls(),
                parallel(
                        follow(follower, flower1ToLaunch2()),
                        sequential(
                                waitUntil(() -> follower.completion() > 0.3),
                                flowerArmUp()
                        )
                ),
                //shoot(),
                flowerArmDown(),
                follow(follower, launch2ToFlower2()),
                intakeBalls(),
                follow(follower, flower2ToLaunch2()),
                flowerArmUp(),
                //shoot(),
                follow(follower, launch2ToPark())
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
            follower.setPose(start);
            schedule(autoRoutine());
            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();
            }
        }
    }

}
