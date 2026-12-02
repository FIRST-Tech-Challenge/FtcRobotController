package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.utils.DButton;
import org.firstinspires.ftc.teamcode.utils.TelemetryMirror;

public class Shooter {
    public static final String STOPPED = "stopped";
    public static final String FIRING = "firing";
    public static final String SUBSYSTEM_NAME = "Shooter";
    public static final String FLYWHEEL = "Flywheel";
    public static final String STARTED = "started";
    public static final String INITIALIZED = "initialized";
    private static final int SHOOTER_FLYWHEEL_DIRECTION = -1; // with unspecified motor, negative power moves the wheel clockwise
    private final DcMotorEx flywheel;
    private final Servo fireServo;

    private boolean initialized = false;

    // Full-power speed in MOTOR-shaft RPM, measured open loop on a fresh battery with the
    // flywheel attached (4414 was measured with last year's flywheel at motor:flywheel 1:1 -
    // recalibrate with the "Flywheel Calibration" OpMode when the flywheel or gearing changes).
    // The encoder counts motor-shaft revs (28/rev), so this stays motor-side even with gearing
    // between motor and flywheel: flywheel-shaft RPM = flywheelSpeedRpm / gearing.
    final double flywheelSpeedRpm = 4414; // RPM

    double flywheelPower = 0.77;

    private static final double minFlywheelPower = 0.1;
    private static final double maxFlywheelPower = 1.0;
    final double FLYWHEEL_RPM_2_CLICKS_PER_SECOND_CONVERSION = (double) 28 /60;
    private double targetVelocity = flywheelPower * flywheelSpeedRpm
            * FLYWHEEL_RPM_2_CLICKS_PER_SECOND_CONVERSION;

    private int lastFlywheelPosition = 0;
    private boolean use_encoder = true;

    public static class FiringServo {
        static double fireDownPos = 0.45;
    }

    final double fireUpPos = 0.15;

    final double firePeriodMs = 100; // ms
    private final ElapsedTime fireTimer = new ElapsedTime();
    double fireTime = 0;
    private static final double LOOP_LAG_WARN_MS = 100; // loop slower than this can swallow brief fire presses
    private final ElapsedTime loopTimer = new ElapsedTime();
    private static ElapsedTime stopWatch = new ElapsedTime();

    final double triggerDZ = 0.25;
    //control vars
    boolean flywheelRunning = false;

    DButton fireButton = new DButton();

    DButton dpadUp = new DButton();
    DButton dpadDown = new DButton();
    private PIDFCoefficients defaultPidCoefficients;

    private static final double MIN_TARGET_TPS = 100;   // don't sign-check tiny targets
    private static final double WRONG_DIR_TPS  = 50;    // ignore noise below this speed
    private static final double WRONG_DIR_MS   = 300;   // sign mismatch allowed before kill
    private static final double STALL_FRACTION = 0.25;  // "responding" = ≥25% of target
    private static final double STALL_MS       = 4000;  // grace for normal spool-up (~2s)
    private boolean flywheelFaulted = false;
    private final ElapsedTime faultTimer = new ElapsedTime();

    public Shooter(DcMotorEx flywheel, Servo fireServo) {
        this.flywheel = flywheel;
        this.fireServo = fireServo;
        // Keep the config-default direction (FORWARD): verified on the robot
        // 2026-11-14 via the servo-bench test — 0.15 = open/fire, 0.45 = closed/rest.
        // A REVERSE override here mirrors both ends and the servo will not hold fire.
    }

    private void killFlywheel(TelemetryMirror tm, String reason) {
        // CRITICAL: leave velocity mode FIRST. setVelocity(0) would NOT stop a
        // rail-locked loop — target 0 vs measured -2060 still commands 100% power.
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setPower(0);  // ZeroPowerBehavior.BRAKE gives active braking
        flywheelFaulted = true;
        tm.addData("FLYWHEEL FAULT", reason);
    }

    private void flywheelFailsafe(TelemetryMirror tm) {

        double target = this.targetVelocity;
        double actual = flywheel.getVelocity();

        boolean wrongDir = Math.abs(target) > MIN_TARGET_TPS
                && Math.abs(actual) > WRONG_DIR_TPS
                && Math.signum(actual) != Math.signum(target);        // catches both rail traps

        boolean stalled = Math.abs(target) > MIN_TARGET_TPS
                && Math.abs(actual) < STALL_FRACTION * Math.abs(target); // dead motor/encoder

        if (wrongDir || stalled) {
            if (faultTimer.milliseconds() > (wrongDir ? WRONG_DIR_MS : STALL_MS)) {
                use_encoder = false; // failsafe to stop using encoder
            }
        } else {
            faultTimer.reset();  // healthy this loop
        }
    }


    private void init(TelemetryMirror telemetryMirror) {
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(use_encoder ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        reset(telemetryMirror); // Ensure firing servo at the starting position
        initialized = true;
        telemetryMirror.addData(SUBSYSTEM_NAME, INITIALIZED + ": " +
                (TELEOP_MODE ? "TeleOp Mode" : "Auto Mode"));
        defaultPidCoefficients = flywheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
    }
    public static class PID {
        static double P = 22;
        static double I = 3;
        static double D = 0;
        static double F = 0;
    }

    private void logMotorAttributes(DcMotorEx flywheel, TelemetryMirror telemetryMirror)
    {
        MotorConfigurationType type = flywheel.getMotorType();
        telemetryMirror.addData("motor type", type.getName());
        telemetryMirror.addData("xmlTag", type.getXmlTag());
        telemetryMirror.addData("ticksPerRev", type.getTicksPerRev());
        telemetryMirror.addData("gearing", type.getGearing());
        telemetryMirror.addData("maxRPM", type.getMaxRPM());
        telemetryMirror.addData("orientation", type.getOrientation());
        telemetryMirror.addData("measured direction", flywheel.getDirection());
        if (use_encoder) {
            telemetryMirror.addData("active PIDF", flywheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER));
        }
    }

    private void getVelocityUsingEncoder(DcMotorEx flywheel, TelemetryMirror telemetryMirror)
    {
        // this calculates the velocity using the encoder. This *should* be consistent with what getVelocity()
        // observes
        double loopSeconds = stopWatch.seconds();
        stopWatch.reset();
        double velocity = (flywheel.getCurrentPosition() - lastFlywheelPosition) / loopSeconds;
        lastFlywheelPosition = flywheel.getCurrentPosition();

        telemetryMirror.addData("Calculated Velocity", velocity);
    }

    public void run(Gamepad gamepad, TelemetryMirror telemetryMirror) {
        if (!initialized) {
            init(telemetryMirror);
        }
        if (use_encoder) {
            flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(PID.P, PID.I, PID.D, PID.F));
        } else if (flywheel.getMode() == DcMotor.RunMode.RUN_USING_ENCODER) {
            flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        telemetryMirror.addData(SUBSYSTEM_NAME, STARTED);
        //double lastMillis = getRuntime();

        if (TELEOP_MODE) {
            dpadUp.update(gamepad.dpad_up);
            dpadDown.update(gamepad.dpad_down);
            // dpad up and down can change flywheel power by 5% of max power
            if (dpadUp.pressed()) {
                flywheelPower = Range.clip(flywheelPower + 0.01, minFlywheelPower, maxFlywheelPower);
            } else if (dpadDown.pressed()) {
                flywheelPower = Range.clip(flywheelPower - 0.01, minFlywheelPower, maxFlywheelPower);
            }

            flywheelRunning = (gamepad.left_trigger > triggerDZ);
            if (flywheelRunning) {
                startFlywheel(telemetryMirror, flywheelPower);
                flywheelFailsafe(telemetryMirror);
            } else {
                stop(telemetryMirror);
                faultTimer.reset();
            }

            telemetryMirror.addData("Current Speed: ", flywheel.getPower());
        }

        // Don't bind keys unless in teleop.
        if (TELEOP_MODE) {
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            if (loopMs > LOOP_LAG_WARN_MS) {
                telemetryMirror.addData("WARNING", String.format(
                        "Shooter loop took %.0f ms (>%.0f ms): a quick tap of the fire button can be missed", loopMs, LOOP_LAG_WARN_MS));
            }
            fireButton.update(gamepad.x);
            telemetryMirror.addData("Fire Button", fireButton.isHeld() ? "held" : "-");
            telemetryMirror.addData("Fire Servo Pos", fireServo.getPosition());
            // Hold the fire position the whole time the button is held (re-commanding
            // it every loop), then keep holding until firePeriodMs has elapsed since
            // the LAST fire command, using a dedicated timer. Measuring the hold with
            // time-between-loops breaks when the opmode loop runs slower than the hold
            // period: the next loop exhausts the budget and immediately resets.
            if (fireButton.isHeld()) {
                fire(telemetryMirror);
                fireTimer.reset();
            } else if (fireTimer.milliseconds() >= firePeriodMs) {
                reset(telemetryMirror);
            }
        }
       // fireTime -= getRuntime() - lastMillis;
    }

    public void stop(TelemetryMirror telemetry) {
        stopFlywheel(telemetry);
    }

    public boolean readyToFire(TelemetryMirror telemetryMirror) {
        // Compare targetVelocity to current velocity - when within tolerance, it's up to expected speed
        double error = Math.abs((targetVelocity - flywheel.getVelocity())/ targetVelocity);
        telemetryMirror.addData("Flywheel error", error);
        return error <= 0.1;
    }

    public void stopFlywheel(TelemetryMirror telemetryMirror) {
        telemetryMirror.addData(FLYWHEEL, STOPPED);
        //flywheel.setVelocity(0);
        flywheel.setPower(0);
    }

    /**
     * Motor-shaft ticks/sec the closed loop commands at power 1.0 with the current tuning
     * constants (magnitude; SHOOTER_FLYWHEEL_DIRECTION is not applied). The Flywheel
     * Calibration OpMode compares this against the open-loop max the hardware reaches to
     * report whether the constant artificially caps full power.
     */
    public double fullPowerTargetTicksPerSecond() {
        return flywheelSpeedRpm * FLYWHEEL_RPM_2_CLICKS_PER_SECOND_CONVERSION;
    }

    /**
     * Sets the teleop flywheel power fraction, clipped to the range startFlywheel enforces.
     * The Flywheel Calibration OpMode sets 1.0 to drive the closed loop at full power.
     */
    public void setFlywheelPower(double power) {
        this.flywheelPower = Range.clip(power, minFlywheelPower, maxFlywheelPower);
    }

    public void startFlywheel(TelemetryMirror telemetryMirror, double power) {
        power = Range.clip(power, minFlywheelPower, maxFlywheelPower);  // com.qualcomm.robotcore.util.Range
        telemetryMirror.addData(FLYWHEEL, power);
        this.targetVelocity = power * flywheelSpeedRpm * FLYWHEEL_RPM_2_CLICKS_PER_SECOND_CONVERSION * SHOOTER_FLYWHEEL_DIRECTION;
        telemetryMirror.addData("use_encoder",use_encoder);
        if (use_encoder) {
            telemetryMirror.addData("Target Velocity: ", targetVelocity);
            telemetryMirror.addData("Measured Velocity: ", flywheel.getVelocity());
            flywheel.setVelocity(targetVelocity);
        } else {
            telemetryMirror.addData("Target Power: ", power);
            flywheel.setPower(power);
            telemetryMirror.addData("Measured Power: ", flywheel.getPower());
        }
    }

    public void fire(TelemetryMirror telemetryMirror) {
        telemetryMirror.addData(SUBSYSTEM_NAME, FIRING);
        fireTime = firePeriodMs;
        fireServo.setPosition(fireUpPos);
    }

    public void reset(TelemetryMirror telemetryMirror) {
        telemetryMirror.addData(SUBSYSTEM_NAME, "reset");
        fireServo.setPosition(FiringServo.fireDownPos);
    }

    private boolean TELEOP_MODE = true;
    public Shooter withAutonomousMode(TelemetryMirror telemetryMirror) {
        enableAutonomousMode(telemetryMirror);
        return this;
    }

    private void enableAutonomousMode(TelemetryMirror telemetryMirror) {
        TELEOP_MODE = false;
    }
}
