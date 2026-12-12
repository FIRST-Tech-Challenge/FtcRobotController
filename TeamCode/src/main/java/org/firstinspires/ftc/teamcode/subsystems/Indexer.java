package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RoboConstants;
import org.firstinspires.ftc.teamcode.utils.Battery;
import org.firstinspires.ftc.teamcode.utils.CachedPower;
import org.firstinspires.ftc.teamcode.utils.LoopTimer;

/**
 * Dumper-style indexer: holds 4 balls, takes in everything, shoots everything at once.
 * The OpMode sets the state every loop (see Coordination in .pm/backlog.md); this class maps state -> motor power.
 *
 * 2026-11-17: target RPM. With INDEXER_VELOCITY_ENABLED, INTAKING / FEEDING hold a target RPM using the
 * encoder (read through RoboConstants.INDEXER_ENCODER_MOTOR_NAME, see there): feedforward kS + kV * target
 * plus kP * error, scaled for the battery. So the indexer keeps its speed when balls load it down or the battery
 * drops. REVERSING is always plain power. The encoder's sign is ignored (speed only), so it works whichever way
 * the encoder counts.
 */
public class Indexer extends SubsystemBase {
    public enum State {
        OFF,
        INTAKING,
        FEEDING,
        FEEDING_SLOW, // shooting, but the flywheel is recovering from the last ball: keep moving slowly, don't stop
        REVERSING
    }

    Telemetry telemetry;
    private final DcMotorEx motor;
    private final DcMotorEx encoder; // null = no encoder found: open loop only
    private final CachedPower out;
    private State state = State.OFF;
    private double appliedPower = 0.0;              // ramped power actually sent to the motor
    private double feedScale = 1.0;                 // FEEDING: 1 = full feed, 0 = the slow feed
    private double rpm = 0.0, targetRpm = 0.0;
    private final ElapsedTime rampTimer = new ElapsedTime();

    private final Flywheel flywheel;

    public Indexer(final HardwareMap hMap, final String motorName, Telemetry telemetry, Flywheel flywheel) {
        this.telemetry = telemetry;
        this.flywheel = flywheel;
        motor = hMap.get(DcMotorEx.class, motorName);
        motor.setDirection(RoboConstants.INDEXER_DIRECTION);
        motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE); // keep balls from drifting into the stopper
        motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0.0);
        out = new CachedPower(motor);
        DcMotorEx enc = null;
        try {
            enc = hMap.get(DcMotorEx.class, RoboConstants.INDEXER_ENCODER_MOTOR_NAME);
        } catch (Exception e) {
            RobotLog.e("[Indexer] encoder motor '%s' not in the config: running open loop",
                    RoboConstants.INDEXER_ENCODER_MOTOR_NAME);
        }
        encoder = enc;
        Battery.init(hMap); // shared battery reading (voltage compensation)
        RobotLog.i("[Indexer] Initialized.");
    }

    public void setState(State state) {
        if (state != this.state) { // new state: forget the jam, start the "how long in this state" timer
            jammed = false;
            stateTimer.reset();
        }
        this.state = state;
    }

    // 2026-11-20 jam (INTAKING with balls stacked against the closed stopper), see RoboConstants INDEXER_JAM_...
    private boolean jammed = false;
    private final ElapsedTime stateTimer = new ElapsedTime(); // since the state changed
    private final ElapsedTime slowTimer = new ElapsedTime();  // since the roller was last at INDEXER_JAM_RPM or faster
    public boolean isJammed() { return jammed; }

    /** Proportional feed (Flywheel.getFeedScale()): FEEDING goes from the slow feed (0) to the full feed (1). */
    public void setFeedScale(double scale) { feedScale = Math.max(0.0, Math.min(1.0, scale)); }
    public State getState() { return state; }

    /** Roller speed in RPM (always positive: the encoder's sign is ignored). */
    public double getRpm() { return rpm; }
    public double getTargetRpm() { return targetRpm; }
    public double getPower() { return appliedPower; }

    /** Old fixed power for a state (used when INDEXER_VELOCITY_ENABLED is off, and for REVERSING). */
    private double powerFor(State s) {
        switch (s) {
            case INTAKING:     return RoboConstants.INDEXER_INTAKE_POWER;
            case FEEDING:      return RoboConstants.INDEXER_FEED_SLOW_POWER
                    + (RoboConstants.INDEXER_FEED_POWER - RoboConstants.INDEXER_FEED_SLOW_POWER) * feedScale;
            case FEEDING_SLOW: return RoboConstants.INDEXER_FEED_SLOW_POWER;
            case REVERSING:    return RoboConstants.INDEXER_REVERSE_POWER;
            case OFF:
            default:           return 0.0;
        }
    }

    /** Target RPM for a state (0 = not speed controlled). */
    private double rpmFor(State s) {
        switch (s) {
            case INTAKING:
                return RoboConstants.INDEXER_INTAKE_RPM;

            case FEEDING:
                return RoboConstants.INDEXER_FEED_SLOW_RPM + (RoboConstants.INDEXER_FEED_RPM - RoboConstants.INDEXER_FEED_SLOW_RPM) * feedScale;

            case FEEDING_SLOW:
                return RoboConstants.INDEXER_FEED_SLOW_RPM;
            default:
                return 0.0;
        }
    }

    @Override
    public void periodic() {
        // Speed from the encoder (bulk-cached), roller RPM, sign ignored
        if (encoder != null) {
            double motorRpm = Math.abs(encoder.getVelocity()) / RoboConstants.INDEXER_TPR * 60.0;
            rpm = motorRpm / RoboConstants.INDEXER_GEAR_RATIO;
        }

        // Read constants every loop so Panels edits take effect live.
        double target;
        targetRpm = rpmFor(state);
        if (RoboConstants.INDEXER_VELOCITY_ENABLED && encoder != null && targetRpm > 0.0) {
            double ff = RoboConstants.INDEXER_kS + RoboConstants.INDEXER_kV * targetRpm;
            double fb = RoboConstants.INDEXER_kP * (targetRpm - rpm);
            double voltScale = RoboConstants.INDEXER_NOMINAL_VOLTAGE / Battery.volts();
            target = Math.max(0.0, Math.min(1.0, (ff + fb) * voltScale)); // never reverse while feeding
        } else {
            // Voltage compensation: same speed at any battery level (2026-11-09). 1.0 stays 1.0.
            target = Battery.comp(powerFor(state));
            if (!RoboConstants.INDEXER_VELOCITY_ENABLED || encoder == null) targetRpm = 0.0;
        }

        // INTAKING: don't shove the balls through the closed stopper (2026-11-20)
        if (state == State.INTAKING) {
            target = Math.min(target, RoboConstants.INDEXER_INTAKE_MAX_POWER);
            if (encoder != null) {
                if (rpm >= RoboConstants.INDEXER_JAM_RPM) slowTimer.reset();
                // 0.4 s grace after starting (it's slow while it spins up), then slow for JAM_S = full, stop pushing
                if (stateTimer.seconds() > 0.4 && slowTimer.seconds() >= RoboConstants.INDEXER_JAM_S) jammed = true;
            }
            if (jammed) target = Math.min(target, RoboConstants.INDEXER_HOLD_POWER);
        }

        double dt = Math.min(rampTimer.seconds(), 0.1); // cap: a long gap between loops shouldn't skip the ramp
        rampTimer.reset();

        // Ramp: speeding up is limited to INDEXER_RAMP_PER_SEC (no current spike); slowing down / stopping is instant.
        // Changing direction (e.g. feed -> reverse) drops to 0 first, then ramps up the other way.
        boolean sameDirection = target * appliedPower >= 0;
        if (!sameDirection) appliedPower = 0.0;
        if (Math.abs(target) <= Math.abs(appliedPower) || RoboConstants.INDEXER_RAMP_PER_SEC <= 0) {
            appliedPower = target;
        } else {
            double step = RoboConstants.INDEXER_RAMP_PER_SEC * dt;
            appliedPower += Math.signum(target) * Math.min(step, Math.abs(target - appliedPower));
        }
        out.set(appliedPower);

        if (!LoopTimer.telemetryNow()) return; // telemetry only every TELEMETRY_PERIOD_MS
        telemetry.addLine("====== Indexer ======");
        telemetry.addData("Indexer/State", state);
        telemetry.addData("Indexer/RPM", "%.0f", rpm);
        telemetry.addData("Indexer/Target RPM", "%.0f", targetRpm);
        telemetry.addData("Indexer/Power", "%.2f", appliedPower);
        if (state == State.INTAKING) telemetry.addData("Indexer/Full (against stopper)", jammed ? "YES: holding only" : "no");
        if (encoder == null) telemetry.addData("Indexer/Encoder", "NOT FOUND (open loop)");
    }
}
