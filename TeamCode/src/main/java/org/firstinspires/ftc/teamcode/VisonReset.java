//This is for red
package org.firstinspires.ftc.teamcode;
import android.graphics.Color;
import android.util.Size;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.opencv.Circle;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.opencv.core.Scalar;

import java.util.ArrayList;
import java.util.List;

@TeleOp
public class VisonReset extends LinearOpMode {
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private ColorBlobLocatorProcessor colorLocatorRed;
    private ColorBlobLocatorProcessor colorLocatorBlue;
    private ColorBlobLocatorProcessor colorLocatorPollen;
    private double distanceFromBasket, distanceFromCenterOfBasket;
    private boolean basket1Active, basket2Active;
    private DcMotor intake, launcher;
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    private class ball{
        private double x;
        private double y;
        private int weight;//this is for the importance of the ball, pollen or nectar
        public ball(double a,double b, int importance){
            x = a;
            y = b;
            weight = importance;
        }
    }
    private ArrayList<ball> ballLocations = new ArrayList<>();



    public void runOpMode() {
        visionPortal.close();

        waitForStart();

        if (opModeIsActive()){
            while (opModeIsActive()) {
                sortAndShowBlobs();
            }
        }
        if (visionPortal!=null){
            visionPortal.close();
        }//end processes
        sleep(100);
    }
    private void initAprilTagAndColorBlob(){
        aprilTag = new AprilTagProcessor.Builder().setDrawCubeProjection(true).build();
//        colorLocatorRed = new ColorBlobLocatorProcessor.Builder()
//                .setTargetColorRange(ColorRange.RED)// Use a predefined color match
//                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
//                .setRoi(ImageRegion.asUnityCenterCoordinates(-0.75, 0.75, 0.75, -0.75))
//                .setDrawContours(true)   // Show contours on the Stream Preview
//                .setBoxFitColor(0)       // Disable the drawing of rectangles
//                .setCircleFitColor(Color.rgb(255, 0, 0)) // Draw a circle
//                .setBlurSize(5)          // Smooth the transitions between different colors in image
//                // the following options have been added to fill in perimeter holes.
//                .setDilateSize(25)       // Expand blobs to fill any divots on the edges
//                .setErodeSize(25)        // Shrink blobs back to original size
//                .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.CLOSING)
//                .build();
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
                .setTargetColorRange(new ColorRange(ColorSpace.HSV,new Scalar( 20, 150,  150), new Scalar(40, 255, 255)))// Use a predefined color match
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
        builder.addProcessor(colorLocatorRed);
        builder.addProcessor(colorLocatorBlue);
        builder.addProcessor(colorLocatorPollen);
        builder.enableLiveView(true);
        VisionPortal visionPortal = builder.build();
        visionPortal.setProcessorEnabled(aprilTag, true);
        sleep(100);
    }
    private void sortAndShowBlobs(){
//        List<ColorBlobLocatorProcessor.Blob> redBlobs = colorLocatorRed.getBlobs();
//        ColorBlobLocatorProcessor.Util.filterByCriteria(ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA, 50, 20000, redBlobs);  // filter out very small blobs.
//        ColorBlobLocatorProcessor.Util.filterByCriteria(ColorBlobLocatorProcessor.BlobCriteria.BY_CIRCULARITY, 0.6, 1, redBlobs);
//
//        List<ColorBlobLocatorProcessor.Blob> blueBlobs = colorLocatorBlue.getBlobs();
//        ColorBlobLocatorProcessor.Util.filterByCriteria(ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA, 50, 20000, blueBlobs);  // filter out very small blobs.
//        ColorBlobLocatorProcessor.Util.filterByCriteria(ColorBlobLocatorProcessor.BlobCriteria.BY_CIRCULARITY, 0.6, 1, blueBlobs);

        List<ColorBlobLocatorProcessor.Blob> pollenBlobs = colorLocatorPollen.getBlobs();
        ColorBlobLocatorProcessor.Util.filterByCriteria(ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA, 400, 20000, pollenBlobs);  // filter out very small blobs.
        ColorBlobLocatorProcessor.Util.filterByCriteria(ColorBlobLocatorProcessor.BlobCriteria.BY_CIRCULARITY, 0.6, 1, pollenBlobs);

        for (ColorBlobLocatorProcessor.Blob b : pollenBlobs) {

            Circle circleFit = b.getCircle();
            telemetry.addLine(String.format("%5.3f      %3d     (%3d,%3d)",
                    b.getCircularity(), (int) circleFit.getRadius(), (int) circleFit.getX(), (int) circleFit.getY()));
        }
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
    private void findBalls(){
        List<ColorBlobLocatorProcessor.Blob> redBlobs = colorLocatorRed.getBlobs();
        for (ColorBlobLocatorProcessor.Blob rb : redBlobs){
            Circle c = rb.getCircle();
            double x = c.getX();
            double y = c.getY();
            double radius = c.getRadius();

        }
    }
    private void launchBalls(){

    }
}
