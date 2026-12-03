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
import com.qualcomm.hardware.limelightvision.LLResult;
import java.util.ArrayList;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RoRobot;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain.DriveParameters;

import com.qualcomm.robotcore.util.Range;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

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

public class BiobuzzAutoV1 extends LinearOpMode {
    public RoRobot robot = null;
    public Limelight3A limelight;

    // Replace with the 4 AprilTag IDs on your target Hive Cell
    private static final List<Integer> TARGET_CELL_IDS = Arrays.asList(1, 2, 3, 4);

    // Tuning constants for turn-in-place alignment
    private static final double KP_TURN = 0.022;
    private static final double MIN_TURN_POWER = 0.12; // Overcomes static friction
    private static final double MAX_TURN_POWER = 0.45;
    private static final double ANGLE_TOLERANCE_DEG = 1.5;


    @Override
    public void runOpMode() {
        robot = new RoRobot(hardwareMap, (LinearOpMode)this);
        robot.initializeAuto();
        Drivetrain drivetrain = robot.drivetrain;


        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        limelight.start();



        DriveParameters slowForward = Drivetrain.getDriveParametersForSlowForward();
        DriveParameters mediumForward = Drivetrain.getDriveParametersForMediumForward();
        DriveParameters fastForward = Drivetrain.getDriveParametersForFastForward();
        DriveParameters turboForward = Drivetrain.getDriveParametersForTurbo();



        // the robot starting pos
        // for init test pos is 0,0,0
        drivetrain.setPoseD(0, 0, 0);

        while (opModeInInit()) {

            drivetrain.updatePose();
            drivetrain.reportPositionData();
        }

        /////////
        //START//
        /////////
        waitForStart();
        int alignedFrames = 0;

        int cnt=0;
        while (opModeIsActive()) {
            LLResult result = limelight.getLatestResult();
            telemetry.addData("loop count", cnt);
            cnt += 1;
            if (result != null && result.isValid()) {
                telemetry.addData("pipeline index", result.getPipelineIndex());
                List<LLResultTypes.FiducialResult> allTags = result.getFiducialResults();
                List<LLResultTypes.FiducialResult> matchingTags = new ArrayList<>();

                // 1. Filter for tags belonging to our target Hive Cell
                String tags = "";
                for (LLResultTypes.FiducialResult tag : allTags) {
                    // for testing, we just say that everything matches
                    int tagId = tag.getFiducialId();
                    if (true || TARGET_CELL_IDS.contains(tagId)) {
                        matchingTags.add(tag);
                        tags += " " + tagId;
                    }
                }

                if (!matchingTags.isEmpty()) {
                    // 2. Check if the first matched tag is upside-down
                    Pose3D tagPose = matchingTags.get(0).getTargetPoseCameraSpace();
                    double rollDeg = tagPose.getOrientation().getRoll(AngleUnit.DEGREES);
                    boolean isUpsideDown = Math.abs(rollDeg) > 135.0;

                    telemetry.addData("Target Cell Visible", true);
                    telemetry.addData("Matching Tags Seen", matchingTags.size());
                    telemetry.addData("Tag Roll (deg)", "%.1f", rollDeg);
                    telemetry.addData("Cell Upside-Down?", isUpsideDown);
                    telemetry.addData("Tag list", tags);

                    // 3. Require at least 2 tags to average the spacing to the cell center
                    if (matchingTags.size() >= 2) {
                        double sumTx = 0.0;
                        for (LLResultTypes.FiducialResult tag : matchingTags) {
                            sumTx += tag.getTargetXDegrees();
                        }
                        double centerTxDeg = sumTx / matchingTags.size();
                        telemetry.addData("Center Error (tx deg)", "%.2f", centerTxDeg);

                        if (Math.abs(centerTxDeg) > ANGLE_TOLERANCE_DEG) {
                            alignedFrames = 0;
                            // Positive tx = target is to the right -> turn clockwise
                            // Flip the sign of turnPower if your robot turns the wrong way
                            double turnPower = centerTxDeg * KP_TURN;
                            turnPower += Math.copySign(MIN_TURN_POWER, turnPower);
                            turnPower = Range.clip(turnPower, -MAX_TURN_POWER, MAX_TURN_POWER);

                            //rotateInPlace(turnPower);
                        } else {
                            //rotateInPlace(0.0);
                            alignedFrames++;
                        }
                    } else {
                        // Only 1 tag visible: stop or slowly scan until a 2nd tag enters view
                        //rotateInPlace(0.0);
                        telemetry.addLine("Waiting for at least 2 tags from cell...");
                    }
                } else {
                    //rotateInPlace(0.0);
                    telemetry.addData("Target Cell Visible", false);
                }
            } else {
                //rotateInPlace(0.0);
                telemetry.addLine("No valid Limelight frame");
            }

            telemetry.addData("Aligned Frames", alignedFrames);
            telemetry.update();
        }




    }

}
