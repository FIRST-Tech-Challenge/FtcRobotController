package org.firstinspires.ftc.teamcode;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Ball Detector Dive", group = "Linear OpMode")
public class ballDetectorDrive extends LinearOpMode {
    private Limelight3A limelight;
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor frontLeftDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;
    @Override
    public void runOpMode() throws InterruptedException {
        // 1. Initialize hardware from the Hardware Map
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        frontLeftDrive = hardwareMap.get(DcMotor.class, "LF");
        backLeftDrive = hardwareMap.get(DcMotor.class, "LR");
        frontRightDrive = hardwareMap.get(DcMotor.class, "RF");
        backRightDrive = hardwareMap.get(DcMotor.class, "RR");

        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        // 2. Start Limelight pipeline and sensor stream
        limelight.pipelineSwitch(0);
        limelight.start();

        telemetry.addData("Status", "Initialized");
        telemetry.update();
        runtime.reset();

        waitForStart();
        runtime.reset();
        while (opModeIsActive()) {
            limelightBallDetector.processLimelight(limelight, telemetry);
            double[] powers = limelightBallDetector.driveToTarget(limelight);
            frontLeftDrive.setPower(powers[0]);
            frontRightDrive.setPower(powers[1]);
            backLeftDrive.setPower(powers[2]);
            backRightDrive.setPower(powers[3]);
            telemetry.addData("Motor Powers", "FL: %.2f | FR: %.2f | BL: %.2f | BR: %.2f",
                    powers[0], powers[1], powers[2], powers[3]);
            telemetry.update();
        }
    }
}
