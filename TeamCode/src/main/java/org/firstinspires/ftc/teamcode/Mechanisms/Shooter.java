package org.firstinspires.ftc.teamcode.Mechanisms;

import com.acmerobotics.dashboard.config.Config;
/**
 * Pure Java flywheel controller (Feedforward + Proportional + Bang-Bang).
 * Contains ZERO REV hardware imports—ready for simulation and 2027 Systemcore.
 */
@Config
public class Shooter {
    private final ShooterIO io;

    // HARDWARE SAFETY & BATTERY CONSTANTS (Used inside setTargetRPM & applyFlywheelOutput)

    // Hard speed limit (RPM) so a typo never commands the flywheel faster than safe mechanical limits.
    // -> Used in: setTargetRPM()
    private static final double MAX_RPM = 5500.0;

    // The standard full-charge voltage of the robot battery.
    // -> Used in: applyFlywheelOutput() to scale motor power up as the battery drains.
    // -> 2027 NOTE: Change 12.0 to 18.0 when switching to the Systemcore 18V battery!
    // -> For the future if there are any changes to the battery change here
    private static final double  VOLTAGE = 12.0;


    // TUNABLE CONTROL CONSTANTS (Live-tunable in FTC Dashboard via @Config)

    // kV (Velocity Feedforward): How much motor power is needed per 1 RPM of target speed.
    // Example: At 2400 RPM, kV * 2400 = 0.00017 * 2400 = 0.408 (40.8% power).
    // -> Used in: applyFlywheelOutput() inside the `ffPower` calculation.
    // -> Tune tip: If the wheel settles consistently below targetRPM, raise kV slightly; if above, lower it.
    public static double kV = 0.00017; // power needed per RPM

    // kS (Static Friction Feedforward): The minimum motor power (0.0 to 1.0) just to overcome
    // bearing friction and get the flywheel barely moving.
    // -> Used in: applyFlywheelOutput() inside the `ffPower` calculation.
    // -> Tune tip: Increase until the wheel barely creeps forward without stalling.
    public static double kS = 0.04;

    // kP (Proportional Feedback Gain): Extra corrective power multiplied by `error` (targetRPM - currentRPM).
    // When a ball enters the flywheel and slows it down by 100 RPM, kP gives an instant power kick
    // (0.0008 * 100 = +0.08 extra power) to recover speed before the next shot.
    // -> Used in: applyFlywheelOutput() inside the `pPower` calculation.
    // -> Tune tip: Raise for faster recovery between shots; lower if the wheel oscillates/surges up and down.
    public static double kP = 0.0008;


    // to tune Temporarily set kP = 0 and bangBangThresholdRPM = 9999, then spin at desired RPM:
    // If Actual RPM is too low -> increase  kV slightly
    // If Actual RPM is too high  -> decrease kV slightly

    // minimum power to overcome bearing drag
    // If wheel is sluggish to start or settles slightly below target at ALL speeds -> increase
    // If wheel overshoots target at low speeds -> decrease (0.01 - 0.03)

    // Fine error correction when near target speed
    // If Actual RPM hovers 20-50 RPM away from target -> increase slightly
    // If Actual RPM vibrates/oscillates rapidly up and down -> decrease

    // If RPM drops further than this below target after a shot, slam 100% power
    // If 2nd shot still drops short (recovery is too slow) -> lower
    // If wheel surges/clicks randomly while idling with no ball -> raise

    // bangBangThresholdRPM: If the wheel is slower than targetRPM by MORE than this many RPM,
    // skip the fine math and slam 100% power (1.0) to spin up as fast as physically possible.
    // -> Used in: applyFlywheelOutput() at the `if (error > bangBangThresholdRPM)` check.
    public static double bangBangThresholdRPM = 120.0;

    //  DRIVER PRESETS & STATE VARIABLES

    // Pre-set target speeds (RPM) mapped to driver buttons.
    // -> Used in: runShooter()
    public static double PRESET_1_RPM = 2400.0;
    public static double PRESET_2_RPM = 2700.0;

    private double targetRPM = PRESET_1_RPM;
    private boolean flywheelEnabled = false;

    public Shooter(ShooterIO io) {
        this.io = io;
        stop();
    }

    public void runShooter(boolean lowerPresetButton, boolean higherPresetButton, boolean stopButton) {
        if (lowerPresetButton) {
            setTargetRpm(PRESET_1_RPM);
        } else if (higherPresetButton) {
            setTargetRpm(PRESET_2_RPM);
        }

        if (stopButton) {
            stop();
            return;
        }

        applyFlywheelOutput();
    }

    public void setTargetRpm(double rpm) {
        this.targetRPM = Math.max(-MAX_RPM, Math.min(MAX_RPM, rpm));
        this.flywheelEnabled = true;
    }


    /**
     * HOW THE FLYWHEEL CONTROLLER WORKS (3 STAGES):
     *
     * Stage 1 - Bang-Bang Spin-Up:
     *   When starting from 0 RPM, `error` is huge. Instead of ramping slowly, we apply full
     *   100% power until `currentRPM` gets within `bangBangThresholdRPM` (120 RPM) of `targetRPM`.
     *
     * Stage 2 - Feedforward + Proportional (FF + P) Cruise Control:
     *   - Feedforward (`ffPower = kS + kV * targetRPM`): Predicts the exact power needed
     *     to hold `targetRPM` against air resistance and friction, even when error = 0.
     *   - Proportional (`pPower = kP * error`): Reacts to real-world disturbances (like a ball
     *     passing through the wheel) by adding power proportional to how far behind `targetRPM` we are.
     *
     * Stage 3 - Battery Voltage Compensation:
     *   A motor at 50% power on a 13.5V fresh battery spins faster than 50% power on an 11.5V tired
     *   battery. Multiplying by `(NOMINAL_VOLTAGE / voltage)` boosts the percentage as the battery
     *   drains so shots land in the exact same spot all match long.
     */
    private void applyFlywheelOutput() {
        if (!flywheelEnabled || targetRPM == 0.0) {
            io.setMotorPower(0.0);
            return;
        }

        double currentRPM = io.getCurrentRPM();
        double error = targetRPM - currentRPM; // Positive = wheel is too slow; Negative = wheel is too fast

        // STAGE 1: Bang-Bang fast spin-up (uses `bangBangThresholdRPM`)
        // [DEBUG TIP]: If `currentRPM` reads 0.0 because the encoder cable is unplugged,
        // `error` will stay larger than `bangBangThresholdRPM` and lock the motor at 100% power!
        if (error > bangBangThresholdRPM) {
            io.setMotorPower(1.0);
            return;
        }

        // STAGE 2: Calculate total motor power using a "Best Guess" + "Correction" approach.

        // 1. FEEDFORWARD (The "Best Guess" / Cruise Control):
        // Estimates the exact power needed to keep the wheel spinning at our target speed without any help.
        // - (kS * Math.signum(targetRPM)): Adds a tiny initial push to overcome static friction
        // (like pushing a heavy box just enough to get it sliding) in the direction we want to spin
        // (+1 for forward, -1 for reverse).
        // - (kV * targetRPM): Adds the steady power required to maintain the desired speed once it's moving.
        double ffPower = (kS * Math.signum(targetRPM)) + (kV * targetRPM);

        // 2. PROPORTIONAL (The "Correction" / Fine-Tuning):
        // Reacts to how far off we are from our target speed right now (`error`).
        // - If we are spinning too slow, it boosts power. If we are spinning too fast, it cuts power.
        // - `kP` controls how aggressively the motor reacts to that difference.
        double pPower = kP * error;

        // STAGE 3: Battery voltage scaling (uses `VOLTAGE`)
        // Guarded with `voltage > 8.0` so a disconnected sensor (0.0V) never divides by zero
        double voltage = io.getBatteryVoltage();
        double voltageScale = (voltage > 8.0) ? (VOLTAGE/voltage) : 1.0;

        // Combine all three and clamp strictly between -1.0 and +1.0 for the motor controller
        double totalPower = (ffPower + pPower) * voltageScale;
        io.setMotorPower(Math.max(-1.0, Math.min(1.0, totalPower)));

    }

    public boolean isAtSpeed(double toleranceRPM) {
        return flywheelEnabled && Math.abs(getCurrentRPM() - targetRPM) <= toleranceRPM;
    }

    public void stop() {
        flywheelEnabled = false;
        io.setMotorPower(0.0);
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public double getCurrentRPM() {
        return io.getCurrentRPM();
    }

    public double getBatteryVoltage() {
        return io.getBatteryVoltage();
    }

}