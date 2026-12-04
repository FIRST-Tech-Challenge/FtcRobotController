package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Mechanisms.MecanumDrive;

@Autonomous(name = "Move Forward Autonomous", group = "Autonomous")
public class BasicAutonomous extends LinearOpMode {

    // Change these to match your drive motors and wheels
    //To change how far it goes, just update `TARGET_INCHES` (`24.0`) at the top.
    // If it drives slightly short or long on the foam tiles,
    // nudge `WHEEL_DIAMETER_INCHES` (`3.937`) slightly up if short or down if it goes too far.
    static final double COUNTS_PER_MOTOR_REV = 537.7;
    static final double DRIVE_GEAR_REDUCTION = 1.0;
    static final double WHEEL_DIAMETER_INCHES = 3.937;

    static final double COUNTS_PER_INCH = (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) /
            (WHEEL_DIAMETER_INCHES * Math.PI);

    // Change this to the distance you want to move forward
    static final double TARGET_INCHES = 50.0;
    static final double DRIVE_SPEED = 0.7;
    static final double TIMEOUT_SEC = 30.0;

    private final MecanumDrive drive = new MecanumDrive();
    private DcMotor[] motors;

    @Override
    public void runOpMode() {
        drive.init(hardwareMap);
        motors = drive.getDriveMotors();

        telemetry.addLine("Ready to Move Forward");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            moveForward(DRIVE_SPEED, TARGET_INCHES, TIMEOUT_SEC);
        }
    }

    public void moveForward(double speed, double inches, double timeoutS) {
        int moveCounts = (int) Math.round(inches * COUNTS_PER_INCH);
        ElapsedTime runtime = new ElapsedTime();

        try {
            for (DcMotor motor : motors) {
                motor.setTargetPosition(motor.getCurrentPosition() + moveCounts);
                motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                motor.setPower(Math.abs(speed));
            }

            while (opModeIsActive() && runtime.seconds() < timeoutS && anyMotorIsBusy()) {
                telemetry.addData("Target Inches", "%.1f", inches);
                telemetry.addData("Time Left (s)", "%.1f", Math.max(0.0, timeoutS - runtime.seconds()));
                telemetry.update();
                idle();
            }
        } finally {
            for (DcMotor motor : motors) {
                motor.setPower(0.0);
                motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            }
        }
    }

    private boolean anyMotorIsBusy() {
        for (DcMotor motor : motors) {
            if (motor.isBusy()) {
                return true;
            }
        }
        return false;
    }
}
