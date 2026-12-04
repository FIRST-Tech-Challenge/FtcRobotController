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
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static java.lang.Math.cos;
import static java.lang.Math.sqrt;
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
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.opencv.core.Scalar;

import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.List;
import com.qualcomm.robotcore.hardware.PwmControl;
@TeleOp
@Disabled
public class BallFinderTest extends LinearOpMode {
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private ColorBlobLocatorProcessor colorLocatorRed;
    private ColorBlobLocatorProcessor colorLocatorBlue;
    private ColorBlobLocatorProcessor colorLocatorPollen;
    private double distanceFromBasket, distanceFromCenterOfBasket;
    private boolean basket1Active, basket2Active;
    private DcMotor intake;
    private DcMotorEx spinner;
    private ServoImplEx launcherBackplate, flower0, flower1;
    private CRServoImplEx transfer0, transfer1, transfer2, launcher0, launcher1;
    private RevColorSensorV3 color0, color1;
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    private ArrayList<double[]> ballLocations = new ArrayList<>();

    //Poses & Paths
    private final Pose startPose = p.of(58, 8, 90);
    private final Pose score1Pose = p.of(58, 8, 90);
    private final Pose flower1Pose = p.of(13, 47, 90);
    private final Pose score2Pose = p.of(58,128,270);
    private final Pose flower2Pose = p.of(47,127,270);

    private Path score1ToFlower1() {return line(score1Pose, flower1Pose).linear(score1Pose, flower1Pose);}
    private Path flower1ToScore2() {return line(flower1Pose, score2Pose).linear(flower1Pose, score2Pose);}
    private Path score2ToFlower2() {return line(score2Pose, flower2Pose).linear(score2Pose, flower2Pose);}
    private Path flower2ToScore2() {return line(flower2Pose, score2Pose).linear(flower2Pose, score2Pose);}

    private Command autoRoutine() {
        return sequential(
                //follow(follower, startToScore1()),
                // Add mechanism commands here.
                follow(follower, score1ToFlower1()),
                follow(follower, flower1ToScore2()),
                follow(follower, score2ToFlower2()),
                follow(follower, flower2ToScore2())
        );
    }

    int powerLevel = 1;
    double spinnerTimer = 0;

    double[] spinnerPower = {0, 2900, 3000, 3300, 3600, 3900, 4200};

    double launchPollen = 0.53, launchNectar = 0.1, flowerPickup0Up=0, flowerPickUp1Up=0, flowerPickup0Down=0, flowerPickUp1Down=0;

    double redNectarRed=1500, redNectarGrn=800, redNectarBlu=700, blueNectarRed=200, blueNectarGrn=500, blueNectarBlu=1600, pollenRed=1700, pollenGrn=3000, pollenBlu=800;

    boolean nectarLaunch=true, pass=true, override=false;

    public void runOpMode() {
        spinner = hardwareMap.get(DcMotorEx.class, "spinner");
        intake = hardwareMap.get(DcMotor.class, "intake");
        spinner.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotor.Direction.FORWARD);
        spinner.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);launcherBackplate = hardwareMap.get(ServoImplEx.class, "launcher");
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
        color0 = hardwareMap.get(RevColorSensorV3.class, "color0");
        color1 = hardwareMap.get(RevColorSensorV3.class, "color1");
        double spinnerP = 18, spinnerI = 0, spinnerD = 0, spinnerF = 14;
        PIDFCoefficients pidfSpinner = new PIDFCoefficients(spinnerP, spinnerI, spinnerD, spinnerF);
        spinner.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfSpinner);


        initAprilTagAndColorBlob();
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        waitForStart();

        if (opModeIsActive()){
            schedule(autoRoutine());
            while (opModeIsActive()) {
                follower.update();
                mapBallsToField();
                telemetry.addLine("Balls on field");
                for(double[] a: ballLocations){
                    telemetry.addData("Ball:", a[0]);
                    telemetry.addData("Ball:", a[1]);
                }
                Scheduler.execute();

                telemetry.update();
                sleep(50);

            }
        }
        if (visionPortal!=null){
            visionPortal.close();
        }
        sleep(100);
    }
    private void initAprilTagAndColorBlob(){
        aprilTag = new AprilTagProcessor.Builder().setDrawCubeProjection(true).build();
        colorLocatorRed = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(ColorRange.RED)// Use a predefined color match
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setRoi(ImageRegion.asUnityCenterCoordinates(-0.75, 0.75, 0.75, -0.75))
                .setDrawContours(true)   // Show contours on the Stream Preview
                .setBoxFitColor(0)       // Disable the drawing of rectangles
                .setCircleFitColor(Color.rgb(255, 0, 0)) // Draw a circle
                .setBlurSize(5)          // Smooth the transitions between different colors in image
                // the following options have been added to fill in perimeter holes.
                .setDilateSize(25)       // Expand blobs to fill any divots on the edges
                .setErodeSize(25)        // Shrink blobs back to original size
                .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.CLOSING)
                .build();
//        colorLocatorBlue = new ColorBlobLocatorProcessor.Builder()
//                .setTargetColorRange(ColorRange.BLUE)// Use a predefined color match
//                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
//                .setRoi(ImageRegion.asUnityCenterCoordinates(-0.75, 0.75, 0.75, -0.75))
//                .setDrawContours(true)   // Show contours on the Stream Preview
//                .setBoxFitColor(0)       // Disable the drawing of rectangles
//                .setCircleFitColor(Color.rgb(0, 0, 255)) // Draw a circle
//                .setBlurSize(5)          // Smooth the transitions between different colors in image
//                // the following options have been added to fill in perimeter holes.
//                .setDilateSize(25)       // Expand blobs to fill any divots on the edges
//                .setErodeSize(25)        // Shrink blobs back to original size
//                .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.CLOSING)
//                .build();
        colorLocatorPollen = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(new ColorRange(ColorSpace.HSV,new Scalar(20, 125,  125), new Scalar(60, 255, 255)))// Use a predefined color match
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setRoi(ImageRegion.asUnityCenterCoordinates(-0.75, 0.75, 0.75, -0.75))
                .setDrawContours(true)   // Show contours on the Stream Preview
                .setBoxFitColor(0)       // Disable the drawing of rectangles
                .setCircleFitColor(Color.rgb(0, 0, 0)) // Draw a circle
                .setBlurSize(5)          // Smooth the transitions between different colors in image
                // the following options have been added to fill in perimeter holes.
                .setDilateSize(15)       // Expand blobs to fill any divots on the edges
                .setErodeSize(15)        // Shrink blobs back to original size
                .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.CLOSING)
                .build();
        VisionPortal.Builder builder = new VisionPortal.Builder();
        builder.setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));
        builder.setCameraResolution(new Size(640, 480));
        sleep(20);
        builder.addProcessor(aprilTag);
        builder.addProcessor(colorLocatorPollen);
        builder.enableLiveView(true);
        VisionPortal visionPortal = builder.build();
        visionPortal.setProcessorEnabled(aprilTag, true);
        sleep(100);
    }
    private void getActiveBasket(){
        List<AprilTagDetection> ad = aprilTag.getDetections();
        int basket1Height = 0;
        int basket1NumberOfDetections = 0;
        int basket2Height = 0;
        int basket2NumberOfDetections = 0;
        for (AprilTagDetection tag :ad){
            //get the correct april tag numbers and make sure the equals thing is right
            if (tag.equals(30)||tag.equals(31)||tag.equals(32)){
                basket1Height+=tag.ftcPose.y;
                basket1NumberOfDetections++;
            }
            else if (tag.equals(30)||tag.equals(31)||tag.equals(32)){
                basket2Height+=tag.ftcPose.y;
                basket2NumberOfDetections++;
            }
        }
        if (basket1Height/basket1NumberOfDetections>basket2Height/basket2NumberOfDetections){
            basket1Active=true;
            basket2Active=false;
        }
        else if (basket1Height/basket1NumberOfDetections<basket2Height/basket2NumberOfDetections){
            basket1Active=false;
            basket2Active=true;
        }
    }
    //This is relative to robot
    private double[] getBallPositionPollen(double ballCenterX, double ballCenterY, double ballRadiusPixels) {
        // Camera calibration
        final double fx = 822.317;
        final double fy = 822.317;
        final double cx = 319.495;
        final double cy = 242.502;

        // Camera setup
        final double cameraAngle = Math.toRadians(8.8);
        final double cameraForwardOffset = 8.0;
        final double cameraRightOffset = 2.0;
        final double ballRadiusInches = 1.4;

        // Estimate camera-to-ball distance
        double distance = ballRadiusInches * Math.sqrt(fx * fx + ballRadiusPixels * ballRadiusPixels) / ballRadiusPixels;

        // Normalized pixel offsets
        double qx = (ballCenterX - cx) / fx;
        double qy = (cy - ballCenterY) / fy;

        // Normalize the viewing ray
        double s = Math.sqrt(qx * qx + qy * qy + 1);

        double nx = qx / s;
        double ny = qy / s;
        double nz = 1.0 / s;

        // Rotate ray into ground coordinate system
        double forwardDirection = nz * Math.cos(cameraAngle) + ny * Math.sin(cameraAngle);

        // Calculate ground coordinates
        double x = cameraForwardOffset + distance * forwardDirection;
        double y = -cameraRightOffset - distance * nx;

        return new double[]{x, y};
    }
    private double[] getBallPositionNectar(double ballCenterX, double ballCenterY, double ballRadiusPixels) {
        // Camera calibration
        final double fx = 822.317;
        final double fy = 822.317;
        final double cx = 319.495;
        final double cy = 242.502;

        // Camera setup
        final double cameraAngle = Math.toRadians(8.8);
        final double cameraForwardOffset = 8.0;
        final double cameraRightOffset = 2.0;
        final double ballRadiusInches = 1.8;

        // Estimate camera-to-ball distance
        double distance = ballRadiusInches * Math.sqrt(fx * fx + ballRadiusPixels * ballRadiusPixels) / ballRadiusPixels;

        // Normalized pixel offsets
        double qx = (ballCenterX - cx) / fx;
        double qy = (cy - ballCenterY) / fy;

        // Normalize the viewing ray
        double s = Math.sqrt(qx * qx + qy * qy + 1);

        double nx = qx / s;
        double ny = qy / s;
        double nz = 1.0 / s;

        // Rotate ray into ground coordinate system
        double forwardDirection = nz * Math.cos(cameraAngle) + ny * Math.sin(cameraAngle);

        // Calculate ground coordinates
        double x = cameraForwardOffset + distance * forwardDirection;
        double y = -cameraRightOffset - distance * nx;

        return new double[]{x, y};
    }
    //This is set up for red, adjusts the color of the locator here and also in the init
    private void mapBallsToField(){
        List<ColorBlobLocatorProcessor.Blob> pollenBlobs = colorLocatorPollen.getBlobs();
        ColorBlobLocatorProcessor.Util.filterByCriteria(ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA, 400, 200000, pollenBlobs);  // filter out very small blobs.
        ColorBlobLocatorProcessor.Util.filterByCriteria(ColorBlobLocatorProcessor.BlobCriteria.BY_CIRCULARITY, 0.6, 1, pollenBlobs);
        List<ColorBlobLocatorProcessor.Blob> nectarBlobs = colorLocatorRed.getBlobs();
        ColorBlobLocatorProcessor.Util.filterByCriteria(ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA, 400, 200000, pollenBlobs);  // filter out very small blobs.
        ColorBlobLocatorProcessor.Util.filterByCriteria(ColorBlobLocatorProcessor.BlobCriteria.BY_CIRCULARITY, 0.6, 1, pollenBlobs);
        double[] robotPosition = new double[]{follower.pose().x(),follower.pose().y(),follower.pose().heading()};

        for (ColorBlobLocatorProcessor.Blob b : pollenBlobs){
            Circle circleFit = b.getCircle();
            double[] position = getBallPositionPollen(circleFit.getX(), circleFit.getY(), circleFit.getRadius());
            double ballX = position[0];
            double ballY = position[1];
            double ballDist = Math.sqrt(ballX*ballX+ballY*ballY);
            double ballAng = Math.atan2(ballY,ballX);
            ballLocations.add(new double[]{
                    robotPosition[0]+Math.cos(robotPosition[2]+ballAng)*ballDist,
                    robotPosition[1]+Math.sin(robotPosition[2]+ballAng)*ballDist,
                    1});
        }
        for (ColorBlobLocatorProcessor.Blob b : nectarBlobs){
            Circle circleFit = b.getCircle();
            double[] position = getBallPositionNectar(circleFit.getX(), circleFit.getY(), circleFit.getRadius());
            double ballX = position[0];
            double ballY = position[1];
            double ballDist = Math.sqrt(ballX*ballX+ballY*ballY);
            double ballAng = Math.atan2(ballY,ballX);
            ballLocations.add(new double[]{
                    robotPosition[0]+Math.cos(robotPosition[2]+ballAng)*ballDist,
                    robotPosition[1]+Math.sin(robotPosition[2]+ballAng)*ballDist,
                    3});
        }
    }
    private void cleanList(ArrayList<double[]> list){
        
    }
    private void getBallPath(){
        Pose robotPose = p.of(follower.pose().x(), follower.pose().y(), follower.pose().heading());
    }

    private void shootPollen(){
        launcherBackplate.setPosition(launchPollen);
        spinner.setVelocity(spinnerPower[2]/60.0*28);
        transfer0.setPower(1);transfer1.setPower(1);transfer2.setPower(1);
        launcher0.setPower(1);launcher1.setPower(1);
    }
    private void shootNectar(){
        launcherBackplate.setPosition(launchPollen);
        spinner.setVelocity(spinnerPower[2]/60.0*28);
        transfer0.setPower(1);transfer1.setPower(1);transfer2.setPower(1);
        launcher0.setPower(1);launcher1.setPower(1);
    }

    private void getFromFlower(){
        flower0.setPosition(.25);flower1.setPosition(.25);
        intake.setPower(1);
        transfer0.setPower(1);transfer1.setPower(1);transfer2.setPower(1);
        launcher0.setPower(-1);launcher1.setPower(-1);
    }
}


















//                List<ColorBlobLocatorProcessor.Blob> pollenBlobs = colorLocatorPollen.getBlobs();
//                ColorBlobLocatorProcessor.Util.filterByCriteria(ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA, 400, 200000, pollenBlobs);  // filter out very small blobs.
//                ColorBlobLocatorProcessor.Util.filterByCriteria(ColorBlobLocatorProcessor.BlobCriteria.BY_CIRCULARITY, 0.6, 1, pollenBlobs);
//
//                telemetry.addLine("Circularity Radius Center");
//                for (ColorBlobLocatorProcessor.Blob b : pollenBlobs) {
//
//                    Circle circleFit = b.getCircle();
//
//                    telemetry.addLine(String.format("%5.3f      %3d     (%3d,%3d)",
//                            b.getCircularity(), (int) circleFit.getRadius(), (int) circleFit.getX(), (int) circleFit.getY()));
//                    double[] position = getBallPositionPollen(circleFit.getX(), circleFit.getY(), circleFit.getRadius());
//
//                    double ballX = position[0];
//                    double ballY = position[1];
//
//                    telemetry.addData("Ball X", ballX);
//                    telemetry.addData("Ball Y", ballY);
//                }