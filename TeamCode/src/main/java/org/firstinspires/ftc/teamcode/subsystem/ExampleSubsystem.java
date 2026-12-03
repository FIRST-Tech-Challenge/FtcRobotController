package org.firstinspires.ftc.teamcode.subsystem;

import org.firstinspires.ftc.teamcode.control.PID;
import org.firstinspires.ftc.teamcode.sensor.Potentiometer;

/**
 * ★ TEMPLATE — copy this when the 2026-27 game is revealed and you know your mechanism. ★
 *
 * <p>It models the most common FTC mechanism shape: a <b>sensor + PID position controller</b>
 * (an arm angle, a lift height, a turret heading…). The pattern:
 * <ol>
 *   <li>Read a position sensor.</li>
 *   <li>Run a PID toward a target in {@link #periodic()} (called every scheduler loop).</li>
 *   <li>Expose {@code setTarget()} / {@code atTarget()} so commands can drive it.</li>
 * </ol>
 *
 * <p>To turn this into a real subsystem after kickoff:
 * <ul>
 *   <li>Take a {@code HardwareMap} in the constructor and {@code get()} your motor/servo + sensor.</li>
 *   <li>Replace {@link Potentiometer} with the right sensor (e.g. {@code Encoder} for a motor).</li>
 *   <li>In {@code periodic()}, send {@code power} to the real actuator (the line is marked TODO).</li>
 *   <li>Add tuning constants to {@code Constants} (e.g. {@code ARM_KP}, target presets).</li>
 * </ul>
 *
 * <p>Then write commands that {@code getRequirements()} return this subsystem, and the
 * scheduler will run them concurrently with driving.
 */
public class ExampleSubsystem implements Subsystem {
    private final Potentiometer sensor;
    private final PID pid = new PID();
    // private DcMotor motor;            // TODO: your real actuator

    private double targetInches;
    private boolean active;
    private final java.util.function.LongSupplier clock;
    private long lastTime;

    public ExampleSubsystem(/* HardwareMap hardwareMap */) {
        this(System::nanoTime);
    }

    public ExampleSubsystem(java.util.function.LongSupplier clock) {
        this.clock = java.util.Objects.requireNonNull(clock, "clock");
        this.sensor = new Potentiometer();
        // this.motor = hardwareMap.get(DcMotor.class, "exampleMotor");
    }

    /** Commands the mechanism to hold a position (inches). */
    public void setTarget(double targetInches) {
        if (!active) {
            lastTime = clock.getAsLong();
            pid.reset();
        }
        this.targetInches = targetInches;
        this.active = true;
    }

    /** @return true once the mechanism is within 0.5" of its target. */
    public boolean atTarget() {
        return Math.abs(targetInches - sensor.getDistance()) < 0.5;
    }

    /** Stops actively holding (lets the mechanism go limp / hold by brake). */
    public void disable() {
        this.active = false;
        // motor.setPower(0);
    }

    @Override
    public void periodic() {
        if (!active) {
            return;
        }
        long now = clock.getAsLong();
        double dt = (now - lastTime) / 1_000_000_000.0;
        lastTime = now;

        double power = pid.update(targetInches, sensor.getDistance(), dt);
        // TODO: send power to the real actuator, e.g. motor.setPower(power);
    }
}
