package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Modules.OpModeStorage;
import org.firstinspires.ftc.teamcode.Modules.RobotConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;


@TeleOp(name = "Field Qualifier TeleOp0")
public class QualifierTeleOpFieldCentric extends OpMode {

    //  hardware declarations
    private Follower follower;
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor intakeMotor;
    private Servo flowerServo;
    private DcMotor elevatorMotor;
    private DcMotorEx pollenFlywheelMotor;
    private DcMotorEx nectarFlywheelMotor;
    private Servo pollenGateServo;
    private Servo nectarGateServo;

    // Intake state tracking variables
    private boolean motorIsSpinning = false;
    private boolean lastButtonState = false;

    // Flower servo tracking state
    private double currentServoPosition = RobotConfig.FLOWER_SERVO_UP_POSITION;
    private boolean lastTriggerState = false;

    // Heading reset tracking state variable
    private boolean lastOptionsButton = false;

    // Manual targets initialized with your exact RobotConfig velocity constants
    private double pollenManualVelocity = RobotConfig.POLLEN_FLYWHEEL_VELOCITY;
    private double nectarManualVelocity = RobotConfig.NECTAR_FLYWHEEL_VELOCITY;

    // Single-click rising-edge trackers for Gamepad 2
    private boolean lastGp2LeftTrigger = false;
    private boolean lastGp2LeftBumper = false;
    private boolean lastGp2RightTrigger = false;
    private boolean lastGp2RightBumper = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        flowerServo = hardwareMap.get(Servo.class, "flowerServo");
        elevatorMotor = hardwareMap.get(DcMotor.class, "elevatorMotor");

        nectarFlywheelMotor = hardwareMap.get(DcMotorEx.class, "nectarFlywheelMotor");
        pollenFlywheelMotor = hardwareMap.get(DcMotorEx.class, "pollenFlywheelMotor");

        pollenGateServo = hardwareMap.get(Servo.class, "pollenGateServo");
        nectarGateServo = hardwareMap.get(Servo.class, "nectarGateServo");

        // Configure flywheels for closed-loop velocity encoder modes
        nectarFlywheelMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        nectarFlywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        pollenFlywheelMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollenFlywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        flowerServo.setDirection(Servo.Direction.REVERSE);

        // Snap servos to your configuration resting points on initialization
        pollenGateServo.setPosition(RobotConfig.POLLEN_GATE_SERVO_CLOSED_POSITION);
        nectarGateServo.setPosition(RobotConfig.NECTAR_GATE_SERVO_CLOSED_POSITION);
        flowerServo.setPosition(RobotConfig.FLOWER_SERVO_UP_POSITION);

        // Reset runtime dynamic values to match configuration on init
        pollenManualVelocity = RobotConfig.POLLEN_FLYWHEEL_VELOCITY;
        nectarManualVelocity = RobotConfig.NECTAR_FLYWHEEL_VELOCITY;

        telemetry.addData("Status", "Initialized Cleanly!");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(OpModeStorage.autonomousEndPose);
        follower.update();
        runtime.reset();
    }

    @Override
    public void loop() {
        // 1. FIELD ORIENTATION RESET (Gamepad 1 Options)
        boolean currentOptionsButton = gamepad1.options;
        if (currentOptionsButton && !lastOptionsButton) {
            Pose resetPose = new Pose(follower.pose().x(), follower.pose().y(), 0.0);
            follower.setPose(resetPose);
        }
        lastOptionsButton = currentOptionsButton;

        // 2. FIELD-CENTRIC DRIVING
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        );
        follower.manual(powers);
        follower.update();

        // 3. INTAKE MOTOR
        boolean currentButtonState = gamepad1.left_bumper;
        if (currentButtonState && !lastButtonState) {
            motorIsSpinning = !motorIsSpinning;
        }
        lastButtonState = currentButtonState;

        // 4. INTAKE & ELEVATOR REVERSE
        if (gamepad1.right_bumper) {
            intakeMotor.setPower(-RobotConfig.INTAKE_POWER);
        } else if (motorIsSpinning) {
            intakeMotor.setPower(RobotConfig.INTAKE_POWER);
        } else {
            intakeMotor.setPower(0.0);
            elevatorMotor.setPower(0.0);
        }

        // 5. FLOWER SERVO
        boolean currentTriggerState = gamepad1.left_trigger > 0.5;
        if (currentTriggerState && !lastTriggerState) {
            if (currentServoPosition == RobotConfig.FLOWER_SERVO_DOWN_POSITION) {
                currentServoPosition = RobotConfig.FLOWER_SERVO_UP_POSITION;
            } else {
                currentServoPosition = RobotConfig.FLOWER_SERVO_DOWN_POSITION;
            }
        }
        lastTriggerState = currentTriggerState;
        flowerServo.setPosition(currentServoPosition);

        // 6. GAMEPAD 2 VELOCITY VARIABLES
        boolean currentGp2LeftTrigger = gamepad2.left_trigger > 0.5;
        boolean currentGp2LeftBumper = gamepad2.left_bumper;
        boolean currentGp2RightTrigger = gamepad2.right_trigger > 0.5;
        boolean currentGp2RightBumper = gamepad2.right_bumper;

        // Pollen (Positive velocity: +1930)
        if (currentGp2LeftTrigger && !lastGp2LeftTrigger) {
            if (Math.abs(pollenManualVelocity) > 1500) {
                pollenManualVelocity -= 10.0;
            }
        }
        if (currentGp2LeftBumper && !lastGp2LeftBumper) {
            if (Math.abs(pollenManualVelocity) < 2500) {
                pollenManualVelocity += 10.0;
            }
        }

        // Nectar (Negative velocity: -2100)
        if (currentGp2RightTrigger && !lastGp2RightTrigger) {
            if (Math.abs(nectarManualVelocity) > 1500) {
                nectarManualVelocity += 10.0; // Moves closer to 0 (slower)
            }
        }
        if (currentGp2RightBumper && !lastGp2RightBumper) {
            if (Math.abs(nectarManualVelocity) < 2500) {
                nectarManualVelocity -= 10.0; // Moves further negative (faster)
            }
        }

        lastGp2LeftTrigger = currentGp2LeftTrigger;
        lastGp2LeftBumper = currentGp2LeftBumper;
        lastGp2RightTrigger = currentGp2RightTrigger;
        lastGp2RightBumper = currentGp2RightBumper;

        // 7. SHOOTER VELOCITY CHECK
        boolean driverWantsToScore = gamepad1.x || gamepad1.b;
        if (driverWantsToScore) {
            pollenFlywheelMotor.setVelocity(pollenManualVelocity);
            nectarFlywheelMotor.setVelocity(nectarManualVelocity);
        } else {
            pollenFlywheelMotor.setVelocity(pollenManualVelocity * 0.75);
            nectarFlywheelMotor.setVelocity(nectarManualVelocity * 0.75);
        }

        // Isolate absolute speed values for comparison checks
        double currentPollenSpeed = Math.abs(pollenFlywheelMotor.getVelocity());
        double currentNectarSpeed = Math.abs(nectarFlywheelMotor.getVelocity());
        double pollenFullTarget = Math.abs(pollenManualVelocity);
        double nectarFullTarget = Math.abs(nectarManualVelocity);

        // Threshold targets update dynamically as Gamepad 2 modifies targets
        double pollenRequiredThreshold = pollenFullTarget * RobotConfig.SHOOTER_FULL_POWER_THRESHOLD;
        boolean pollenReady = currentPollenSpeed >= pollenRequiredThreshold;

        double nectarRequiredThreshold = nectarFullTarget * RobotConfig.SHOOTER_FULL_POWER_THRESHOLD;
        boolean nectarReady = currentNectarSpeed >= nectarRequiredThreshold;

        // 8. POLLEN GATE CONTROL
        if (gamepad1.x && pollenReady) {
            pollenGateServo.setPosition(RobotConfig.POLLEN_GATE_SERVO_OPEN_POSITION);
        } else {
            pollenGateServo.setPosition(RobotConfig.POLLEN_GATE_SERVO_CLOSED_POSITION);
        }

        // 9. NECTAR GATE CONTROL
        if (gamepad1.b && nectarReady) {
            nectarGateServo.setPosition(RobotConfig.NECTAR_GATE_SERVO_OPEN_POSITION);
        } else {
            nectarGateServo.setPosition(RobotConfig.NECTAR_GATE_SERVO_CLOSED_POSITION);
        }

        telemetry.addData("Heading (deg)", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Pollen Target", Math.abs(pollenManualVelocity));
        telemetry.addData("Pollen Threshold", pollenRequiredThreshold);
        telemetry.addData("Pollen Actual Vel", currentPollenSpeed);
        telemetry.addData("Nectar Target", Math.abs(nectarManualVelocity));
        telemetry.addData("Nectar Threshold", nectarRequiredThreshold);
        telemetry.addData("Nectar Actual Vel", currentNectarSpeed);



    }
}
