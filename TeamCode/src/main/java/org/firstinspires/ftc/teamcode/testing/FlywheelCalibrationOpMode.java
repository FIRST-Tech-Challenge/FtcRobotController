package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.robot.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.Shooter;
import org.firstinspires.ftc.teamcode.utils.DButton;
import org.firstinspires.ftc.teamcode.utils.TelemetryMirror;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Calibrates and validates the flywheel's full-power speed for the CURRENT flywheel and
 * gearing, for updating {@code Shooter.flywheelSpeedRpm}.
 *
 * <p>Two runs:
 * <ol>
 *   <li><b>A - open-loop calibration</b> (clear the wheel first!): full power via
 *       {@code RUN_WITHOUT_ENCODER} + {@code setPower(+-1.0)}. Deliberately open loop: in
 *       Shooter's closed-loop mode the target can never exceed
 *       {@code flywheelSpeedRpm * 28 / 60}, so the PID caps at the very constant being
 *       calibrated - the true maximum is only measurable open loop. Reports the plateau in
 *       ticks/s, motor and flywheel RPM, drag as % of motor free speed (the wheel tuned
 *       with last year read 4414 RPM = 73.6% of 6000), the suggested constant, and
 *       spool-up t63/t90/t95 from standstill.</li>
 *   <li><b>Y - closed-loop validation</b> (after a completed A run): drives the real
 *       Shooter at power 1.0 through the same code path as a held teleop trigger (same
 *       PIDF, conversion, and failsafe), then reports whether
 *       {@code Shooter.flywheelSpeedRpm} artificially caps the speed below what the
 *       hardware reached open loop.</li>
 * </ol>
 *
 * <p>B aborts a run. Dpad up/down adjusts the gear ratio (motor revs per flywheel rev),
 * which only converts the REPORTED flywheel RPM: the encoder counts motor-shaft revs, so
 * the velocity loop and {@code Shooter.flywheelSpeedRpm} are motor-side either way.
 *
 * <p>Battery state matters - run on a fresh battery, the condition the 4414 measurement
 * was taken under; each run's results include the battery voltage at its start.
 *
 * <p>If the flywheel motor model ever changes, update {@link #TICKS_PER_REV} here AND
 * {@code Shooter.FLYWHEEL_RPM_2_CLICKS_PER_SECOND_CONVERSION} (28/60) to match.
 */
@TeleOp(name = "Flywheel Calibration", group = "Utility")
public class FlywheelCalibrationOpMode extends LinearOpMode {

    // Motor facts: goBILDA 6000 RPM @ 28 ticks/rev on the motor shaft (1:1 gearbox).
    // Mirrors Shooter.java: SHOOTER_FLYWHEEL_DIRECTION = -1 and
    // FLYWHEEL_RPM_2_CLICKS_PER_SECOND_CONVERSION = 28/60.
    private static final int TICKS_PER_REV = 28;
    private static final int DIRECTION = -1;
    private static final double MOTOR_FREE_SPEED_RPM = 6000;
    private static final double FULL_POWER = 1.0;

    // Gearing (motor revs per flywheel rev): reporting only, adjustable with dpad up/down.
    private static final double GEAR_RATIO_STEP = 0.1;
    private static final double GEAR_RATIO_MIN = 0.1;
    private static final double GEAR_RATIO_MAX = 10.0;
    private double gearRatio = 1.0;

    // Plateau detection: once at least MIN_SPOOL_SECONDS have passed, compare the most
    // recent 1s window against the 1s window before it; plateaued when they agree to
    // within PLATEAU_TOLERANCE. The prior window slides over the spool-up, so a fast
    // wheel simply finishes sooner rather than triggering early.
    private static final double MIN_SPOOL_SECONDS = 2.0;
    private static final double WINDOW_SECONDS = 1.0;
    private static final double PLATEAU_TOLERANCE = 0.005;
    private static final double MAX_RUN_SECONDS = 12.0;

    private static final double STALL_CHECK_SECONDS = 2.0;
    private static final double STALL_TICKS_PER_SEC = 100;

    // The constant "artificially caps" when the ticks/sec it commands at full power sit
    // more than CAP_TOLERANCE below the open-loop max (the tolerance absorbs plateau
    // measurement noise and battery sag between the two runs).
    private static final double CAP_TOLERANCE = 0.05;

    private enum State { IDLE, OPEN_RUNNING, VALIDATE_RUNNING }

    private final ElapsedTime runTimer = new ElapsedTime();
    /** Samples since the power step: {seconds, |ticks/s|}. */
    private final List<double[]> samples = new ArrayList<>();
    /** Result lines from the finished runs; re-printed every loop so they survive telemetry autoClear. */
    private final List<String> results = new ArrayList<>();
    private final DButton buttonA = new DButton();
    private final DButton buttonB = new DButton();
    private final DButton buttonY = new DButton();
    private final DButton dpadUp = new DButton();
    private final DButton dpadDown = new DButton();

    /** Synthetic full-trigger gamepad: validation drives Shooter's real teleop path. */
    private final Gamepad shooterGamepad = new Gamepad();

    /** Open-loop max of the last completed A run, in ticks/s; 0 = no usable result yet. */
    private double openMaxTicksPerSec = 0;
    private double runBatteryVoltage = 0;

    @Override
    public void runOpMode() {
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, RobotConstants.Motor.FLYWHEEL);
        Servo launchServo = hardwareMap.get(Servo.class, RobotConstants.Motor.LAUNCH_SERVO);
        TelemetryMirror mirror = new TelemetryMirror(telemetry, false);
        shooterGamepad.left_trigger = 1.0f;

        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flywheel.setPower(0);

        telemetry.addData("Flywheel motor", RobotConstants.Motor.FLYWHEEL);
        telemetry.addData("Battery", batteryText(batteryVoltage()));
        telemetry.addData("Status", "READY - clear the wheel, then press A to spool");
        telemetry.addLine("A calibrates open loop; Y validates closed loop; B aborts");
        telemetry.update();
        waitForStart();

        State state = State.IDLE;
        // Rebuilt fresh at the start of every validation run: a tripped failsafe latches
        // use_encoder off for the Shooter instance, and a re-run must start clean.
        Shooter shooter = null;

        while (opModeIsActive()) {
            buttonA.update(gamepad1.a);
            buttonB.update(gamepad1.b);
            buttonY.update(gamepad1.y);
            dpadUp.update(gamepad1.dpad_up);
            dpadDown.update(gamepad1.dpad_down);

            if (buttonB.pressed() && state != State.IDLE) {
                flywheel.setPower(0);
                state = State.IDLE;
                results.clear();
                results.add("Run ABORTED - press A to re-calibrate or Y to re-validate");
            }

            switch (state) {
                case IDLE: {
                    if (dpadUp.pressed()) {
                        gearRatio = Range.clip(gearRatio + GEAR_RATIO_STEP, GEAR_RATIO_MIN, GEAR_RATIO_MAX);
                    }
                    if (dpadDown.pressed()) {
                        gearRatio = Range.clip(gearRatio - GEAR_RATIO_STEP, GEAR_RATIO_MIN, GEAR_RATIO_MAX);
                    }
                    telemetry.addData("Status", openMaxTicksPerSec > 0
                            ? "A re-calibrates; Y validates the closed loop"
                            : "Press A to spool (wheel clear!)");
                    if (buttonY.pressed() && openMaxTicksPerSec <= 0) {
                        telemetry.addData("Status", "Press A (open-loop calibration) first - Y compares against its result");
                    }
                    telemetry.addData("Battery", batteryText(batteryVoltage()));
                    telemetry.addData("Gearing (motor:flywheel)", String.format(Locale.US,
                            "%.1f:1 (dpad up/down); flywheel RPM = motor RPM / %.1f", gearRatio, gearRatio));
                    for (String line : results) {
                        telemetry.addLine(line);
                    }
                    if (buttonA.pressed()) {
                        samples.clear();
                        results.clear();
                        runTimer.reset();
                        runBatteryVoltage = batteryVoltage();
                        // Force open loop: a previous validation leaves RUN_USING_ENCODER.
                        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                        flywheel.setPower(FULL_POWER * DIRECTION);
                        state = State.OPEN_RUNNING;
                    } else if (buttonY.pressed() && openMaxTicksPerSec > 0) {
                        samples.clear();
                        results.clear();
                        runTimer.reset();
                        runBatteryVoltage = batteryVoltage();
                        shooter = new Shooter(flywheel, launchServo);
                        shooter.setFlywheelPower(FULL_POWER);
                        state = State.VALIDATE_RUNNING;
                    }
                    break;
                }

                case OPEN_RUNNING: {
                    flywheel.setPower(FULL_POWER * DIRECTION);
                    double t = runTimer.seconds();
                    double v = Math.abs(flywheel.getVelocity());
                    samples.add(new double[]{t, v});

                    telemetry.addData("Status", "SPOOLING (open loop, full power) - B aborts");
                    telemetry.addData("elapsed", String.format(Locale.US, "%.2f s", t));
                    telemetry.addData("velocity", String.format(Locale.US, "%.0f ticks/s (%.0f RPM)",
                            v, FlywheelCalibrationMath.ticksPerSecToMotorRpm(v, TICKS_PER_REV)));

                    if (t > STALL_CHECK_SECONDS && v < STALL_TICKS_PER_SEC) {
                        flywheel.setPower(0);
                        state = State.IDLE;
                        openMaxTicksPerSec = 0;
                        results.clear();
                        results.add(String.format(Locale.US,
                                "FAULT: FLYWHEEL '%s' not responding: below %.0f ticks/s after %.1f s at full power - check wiring/config",
                                RobotConstants.Motor.FLYWHEEL, STALL_TICKS_PER_SEC, STALL_CHECK_SECONDS));
                        break;
                    }

                    boolean timedOut = t > MAX_RUN_SECONDS;
                    if (timedOut || (t > MIN_SPOOL_SECONDS
                            && FlywheelCalibrationMath.isPlateaued(samples, t, WINDOW_SECONDS, PLATEAU_TOLERANCE))) {
                        double plateau = FlywheelCalibrationMath.windowAverage(samples, t - WINDOW_SECONDS, t);
                        flywheel.setPower(0);
                        state = State.IDLE;
                        openMaxTicksPerSec = plateau;
                        reportCalibration(plateau, timedOut);
                    }
                    break;
                }

                case VALIDATE_RUNNING: {
                    // The real teleop path at a held full trigger: same PIDF, conversion,
                    // and failsafe Shooter uses in a match.
                    shooter.run(shooterGamepad, mirror);
                    double t = runTimer.seconds();
                    double v = Math.abs(flywheel.getVelocity());
                    samples.add(new double[]{t, v});

                    telemetry.addData("Status", "VALIDATING (closed loop, power 1.0) - B aborts");
                    telemetry.addData("elapsed", String.format(Locale.US, "%.2f s", t));
                    telemetry.addData("velocity", String.format(Locale.US, "%.0f ticks/s", v));

                    if (flywheel.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
                        // Shooter's failsafe flipped the motor out of encoder mode mid-run.
                        flywheel.setPower(0);
                        state = State.IDLE;
                        results.clear();
                        results.add("VALIDATION INCONCLUSIVE: Shooter failsafe tripped - spool-up");
                        results.add("exceeded its 4 s stall window (STALL_MS). Real teleop would drop");
                        results.add("to open-loop power. Check the flywheel, then re-run A then Y.");
                        break;
                    }

                    boolean timedOut = t > MAX_RUN_SECONDS;
                    if (timedOut || (t > MIN_SPOOL_SECONDS
                            && FlywheelCalibrationMath.isPlateaued(samples, t, WINDOW_SECONDS, PLATEAU_TOLERANCE))) {
                        double plateau = FlywheelCalibrationMath.windowAverage(samples, t - WINDOW_SECONDS, t);
                        flywheel.setPower(0);
                        state = State.IDLE;
                        reportValidation(plateau, timedOut, shooter);
                    }
                    break;
                }
            }
            telemetry.update();
        }
        flywheel.setPower(0);
    }

    /**
     * Fills {@link #results} for a finished open-loop run: the measured max in ticks/s,
     * motor and flywheel RPM, drag, the suggested constant, and spool-up times.
     */
    private void reportCalibration(double plateauTicksPerSec, boolean timedOut) {
        if (plateauTicksPerSec <= 0) {
            openMaxTicksPerSec = 0;
            results.add("FAULT: plateau reading was " + plateauTicksPerSec + " ticks/s - no result");
            return;
        }
        double motorRpm = FlywheelCalibrationMath.ticksPerSecToMotorRpm(plateauTicksPerSec, TICKS_PER_REV);
        double flywheelRpm = FlywheelCalibrationMath.motorRpmToFlywheelRpm(motorRpm, gearRatio);
        double pctOfFree = 100.0 * motorRpm / MOTOR_FREE_SPEED_RPM;

        results.add(timedOut
                ? "WARNING: no clean plateau within " + (int) MAX_RUN_SECONDS + " s; numbers are the last 1 s window"
                : "Plateau confirmed");
        results.add(String.format(Locale.US,
                "Open-loop max: %.0f ticks/s = %.0f motor RPM (%.0f flywheel RPM at %.1f:1 gearing)",
                plateauTicksPerSec, motorRpm, flywheelRpm, gearRatio));
        results.add(String.format(Locale.US, "Drag: %.1f%% of motor free speed (%.0f RPM)",
                pctOfFree, MOTOR_FREE_SPEED_RPM));
        results.add(String.format(Locale.US, "Suggested Shooter.flywheelSpeedRpm = %.0f (motor-shaft RPM)", motorRpm));
        results.add(String.format(Locale.US, "Spool-up from standstill: t63 = %s, t90 = %s, t95 = %s",
                secondsOrNa(FlywheelCalibrationMath.timeToFraction(samples, plateauTicksPerSec, 0.63)),
                secondsOrNa(FlywheelCalibrationMath.timeToFraction(samples, plateauTicksPerSec, 0.90)),
                secondsOrNa(FlywheelCalibrationMath.timeToFraction(samples, plateauTicksPerSec, 0.95))));
        results.add("Battery at run: " + batteryText(runBatteryVoltage));
        results.add("Next: press Y to validate the closed loop against this max");
    }

    /**
     * Fills {@link #results} for a finished closed-loop validation: what the tuned Shooter
     * actually achieves at power 1.0, and the capped / not-capped verdict against the
     * open-loop max.
     */
    private void reportValidation(double plateauTicksPerSec, boolean timedOut, Shooter shooter) {
        double motorRpm = FlywheelCalibrationMath.ticksPerSecToMotorRpm(plateauTicksPerSec, TICKS_PER_REV);
        double flywheelRpm = FlywheelCalibrationMath.motorRpmToFlywheelRpm(motorRpm, gearRatio);
        double commandedCap = shooter.fullPowerTargetTicksPerSecond();
        double commandedRpm = FlywheelCalibrationMath.ticksPerSecToMotorRpm(commandedCap, TICKS_PER_REV);
        FlywheelCalibrationMath.CapVerdict verdict =
                FlywheelCalibrationMath.capVerdict(openMaxTicksPerSec, commandedCap, CAP_TOLERANCE);
        double suggestedRpm = FlywheelCalibrationMath.ticksPerSecToMotorRpm(openMaxTicksPerSec, TICKS_PER_REV);

        results.add(timedOut
                ? "WARNING: no clean plateau within " + (int) MAX_RUN_SECONDS + " s; numbers are the last 1 s window"
                : "Plateau confirmed");
        results.add(String.format(Locale.US,
                "Closed-loop plateau (Shooter at power 1.0): %.0f ticks/s = %.0f motor RPM (%.0f flywheel RPM at %.1f:1 gearing)",
                plateauTicksPerSec, motorRpm, flywheelRpm, gearRatio));
        results.add(String.format(Locale.US, "Open-loop max (A run): %.0f ticks/s", openMaxTicksPerSec));
        results.add("Battery at run: " + batteryText(runBatteryVoltage));
        results.add(String.format(Locale.US,
                "Shooter.flywheelSpeedRpm = %.0f commands %.0f ticks/s at power 1.0",
                commandedRpm, commandedCap));

        if (verdict == FlywheelCalibrationMath.CapVerdict.CAPPED) {
            double pctUnavailable = 100.0 * (openMaxTicksPerSec - commandedCap) / openMaxTicksPerSec;
            results.add(String.format(Locale.US,
                    "CAPPED: the constant targets %.0f ticks/s but the motor reached %.0f open loop - %.1f%% of full speed is unavailable",
                    commandedCap, openMaxTicksPerSec, pctUnavailable));
            results.add(String.format(Locale.US,
                    "Fix: set Shooter.flywheelSpeedRpm = %.0f (motor-shaft RPM), rebuild, then re-run A and Y to confirm",
                    suggestedRpm));
        } else {
            results.add(String.format(Locale.US,
                    "Not capped: the %.0f ticks/s target is within %.0f%% of the open-loop max (%.0f ticks/s)",
                    commandedCap, 100.0 * CAP_TOLERANCE, openMaxTicksPerSec));
        }
        if (plateauTicksPerSec < commandedCap * (1.0 - CAP_TOLERANCE)) {
            results.add(String.format(Locale.US,
                    "Closed loop reached only %.0f%% of its own target - constant above the real max or battery low; suggested flywheelSpeedRpm: %.0f",
                    100.0 * plateauTicksPerSec / commandedCap, suggestedRpm));
        }
    }

    private double batteryVoltage() {
        double voltage = 0;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            voltage = Math.max(voltage, sensor.getVoltage());
        }
        return voltage;
    }

    private static String batteryText(double voltage) {
        return voltage > 0 ? String.format(Locale.US, "%.1f V", voltage) : "n/a";
    }

    private static String secondsOrNa(double seconds) {
        return Double.isNaN(seconds) ? "n/a" : String.format(Locale.US, "%.2f s", seconds);
    }
}
