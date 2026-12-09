package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import java.util.Arrays;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.Telemetry;


@TeleOp(name = "Limelight Ball Detector", group = "Linear OpMode")
public class limelightBallDetector extends LinearOpMode {
    private Limelight3A limelight;
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor frontLeftDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;
    private static final double KP_STEER = 0.01;  // Power per degree of horizontal error (tx)
    private static final double KP_DRIVE = -0.02;  // Power per degree of vertical error (ty)

    private static final double TARGET_TY = -18.5;  // Target ty value when at the desired stopping distance
    private static final double MAX_POWER = 0.4;  // Limit drive speed for safety

    @Override
    public void runOpMode() throws InterruptedException {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        frontLeftDrive = hardwareMap.get(DcMotor.class, "LF");
        backLeftDrive = hardwareMap.get(DcMotor.class, "LR");
        frontRightDrive = hardwareMap.get(DcMotor.class, "RF");
        backRightDrive = hardwareMap.get(DcMotor.class, "RR");

        telemetry.setMsTransmissionInterval(11);

        limelight.pipelineSwitch(0);

        limelight.start();
        telemetry.addData(">", "Robot Ready.  Press Play.");
        telemetry.update();
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        // Wait for the game to start (driver presses START)
        telemetry.addData("Status", "Initialized");
        telemetry.update();
        runtime.reset();

        waitForStart();
        while (opModeIsActive()) {
            LLStatus status = limelight.getStatus();
            if (status != null) {
                telemetry.addData("Name", status.getName());
                //telemetry.addData("LL", "Temp: %.1fC, CPU: %.1f%%, FPS: %d",
                        //status.getTemp(), status.getCpu(), (int) status.getFps());
                telemetry.addData("Pipeline", "Index: %d, Type: %s",
                        status.getPipelineIndex(), status.getPipelineType());
            } else {
                telemetry.addData("Limelight Status", "NULL (Check ethernet / power)");
            }

            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                Pose3D botpose = result.getBotpose();
                double captureLatency = result.getCaptureLatency();
                double targetingLatency = result.getTargetingLatency();
                double parseLatency = result.getParseLatency();
                //telemetry.addData("LL Latency", captureLatency + targetingLatency);
                //telemetry.addData("Parse Latency", parseLatency);

                if (result.getPythonOutput() != null) {
                    //telemetry.addData("PythonOutput", Arrays.toString(result.getPythonOutput()));
                }

                telemetry.addData("tx", result.getTx());
                telemetry.addData("txnc", result.getTxNC());
                telemetry.addData("ty", result.getTy());
                telemetry.addData("tync", result.getTyNC());

                if (botpose != null) {
                    telemetry.addData("Botpose", botpose.toString());
                }

                List<LLResultTypes.DetectorResult> detectorResults = result.getDetectorResults();
                if (detectorResults != null && !detectorResults.isEmpty()) {
                    for (LLResultTypes.DetectorResult dr : detectorResults) {
                        telemetry.addData("Detector", "Class: %s, Area: %.2f, X: %.2f°, Y: %.2f°",
                                dr.getClassName(), dr.getTargetArea(), dr.getTargetXDegrees(), dr.getTargetYDegrees());
                    }
                } else {
                    telemetry.addData("Detector", "No objects detected in frame");
                }
            } else {
                telemetry.addData("Limelight Result", "No valid target or result");
            }
            double axial   = -gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
            double lateral =  gamepad1.left_stick_x;
            double yaw     =  gamepad1.right_stick_x;

            double frontLeftPower  = axial + lateral + yaw;
            double frontRightPower = axial - lateral - yaw;
            double backLeftPower   = axial - lateral + yaw;
            double backRightPower  = axial + lateral - yaw;
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.addData("Front left/Right", "%4.2f, %4.2f", frontLeftPower, frontRightPower);
            telemetry.addData("Back  left/Right", "%4.2f, %4.2f", backLeftPower, backRightPower);
            telemetry.update();
        }
    }
    /**
     * Reads Limelight hardware status and pipeline results, streaming metrics
     * and target detector outputs directly to Telemetry.
     *
     * @param limelight The initialized Limelight3A instance
     * @param telemetry The active Telemetry instance
     */
    public static void processLimelight(Limelight3A limelight, Telemetry telemetry) {
        if (limelight == null || telemetry == null) return;

        LLStatus status = limelight.getStatus();
        if (status != null) {
            telemetry.addData("Name", status.getName());
            telemetry.addData("LL", "Temp: %.1fC, CPU: %.1f%%, FPS: %d",
                    status.getTemp(), status.getCpu(), (int) status.getFps());
            telemetry.addData("Pipeline", "Index: %d, Type: %s",
                    status.getPipelineIndex(), status.getPipelineType());
        } else {
            telemetry.addData("Limelight Status", "NULL (Check ethernet / power)");
        }

        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            Pose3D botpose = result.getBotpose();
            telemetry.addData("tx", result.getTx());
            telemetry.addData("ty", result.getTy());
            if (botpose != null) {
                telemetry.addData("Botpose", botpose.toString());
            }
            List<LLResultTypes.DetectorResult> detectorResults = result.getDetectorResults();
            if (detectorResults != null && !detectorResults.isEmpty()) {
                for (LLResultTypes.DetectorResult dr : detectorResults) {
                    telemetry.addData("Detector", "Class: %s, Area: %.2f, X: %.2f°, Y: %.2f°",
                            dr.getClassName(), dr.getTargetArea(), dr.getTargetXDegrees(), dr.getTargetYDegrees());
                }
            } else {
                telemetry.addData("Detector", "No objects detected in frame");
            }
        } else {
            telemetry.addData("Limelight Result", "No valid target or result");
        }
    }
    public static double[] driveToTarget(Limelight3A limelight) {
        if (limelight == null) return new double[]{0, 0, 0, 0};

        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            double tx = LimelightFilters.filterTx(result.getTx());
            double ty = LimelightFilters.filterTy(result.getTy());

            // 1. Calculate turn power to center the target (tx -> 0)
            double yawPower = tx * KP_STEER;

            // 2. Calculate forward power to reach the target distance (ty -> TARGET_TY)
            double driveError = TARGET_TY - ty;
            double axialPower = driveError * KP_DRIVE;

            // 3. Clamp output speeds for safety
            yawPower = Range.clip(yawPower, -MAX_POWER, MAX_POWER);
            axialPower = Range.clip(axialPower, -MAX_POWER, MAX_POWER);

            // 4. Mecanum Drive math (Axial drive + Yaw turn)
            double frontLeftPower  = axialPower  + yawPower;
            double frontRightPower = axialPower  - yawPower;
            double backLeftPower   = axialPower  + yawPower;
            double backRightPower  = axialPower  - yawPower;

            return new double[]{frontLeftPower, frontRightPower, backLeftPower, backRightPower};
        }

        // Return zero power if target lost
        return new double[]{0, 0, 0, 0};
    }


}
