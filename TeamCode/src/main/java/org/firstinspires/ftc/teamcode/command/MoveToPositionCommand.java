package org.firstinspires.ftc.teamcode.command;

import java.util.Collections;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import java.util.concurrent.TimeUnit;
import java.util.function.LongSupplier;

import org.firstinspires.ftc.teamcode.control.PID;
import org.firstinspires.ftc.teamcode.hardware.DriveMath;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.Subsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

/**
 * Command to move robot to a target pose (x, y, heading) using odometry feedback.
 *
 * <p>Drives field-relative PID output rotated into the robot frame, and only declares itself
 * finished once it has stayed within tolerance (Constants.POSITION_TOLERANCE /
 * HEADING_TOLERANCE) continuously for Constants.POSITION_SETTLING_MS — this avoids the
 * "finished too early / jitter at the target" problem.
 */
public class MoveToPositionCommand implements Command {
    private final LongSupplier clock;
    private CommandResult result = CommandResult.RUNNING;
    private DriveSubsystem drive;
    private Odometry odometry;
    private double targetX;
    private double targetY;
    private final double targetHeading;
    private double activeTargetHeading;
    private long timeoutMs;

    private PID pidX;
    private PID pidY;
    private PID pidHeading;
    private long startTime;
    private long lastTime;
    private long settleStart = 0;
    private boolean settling; // nanoTime can be negative; do not use timestamp sentinels
    private boolean finished = false;

    /**
     * Constructor for MoveToPositionCommand.
     * @param drive drive subsystem for motor output
     * @param odometry odometry system for position tracking
     * @param targetX target X position in inches
     * @param targetY target Y position in inches
     * @param targetHeading target heading in degrees (-999 to keep current heading)
     * @param timeoutMs timeout in milliseconds (0 = no timeout)
     */
    public MoveToPositionCommand(DriveSubsystem drive, Odometry odometry,
                                double targetX, double targetY, double targetHeading, long timeoutMs) {
        this(drive, odometry, targetX, targetY, targetHeading, timeoutMs, System::nanoTime);
    }

    /** Clock must return monotonic nanoseconds; injectable for deterministic tests. */
    public MoveToPositionCommand(DriveSubsystem drive, Odometry odometry,
                                double targetX, double targetY, double targetHeading, long timeoutMs,
                                LongSupplier clock) {
        this.clock = Objects.requireNonNull(clock, "clock");
        this.drive = drive;
        this.odometry = odometry;
        this.targetX = targetX;
        this.targetY = targetY;
        this.targetHeading = targetHeading;
        this.timeoutMs = timeoutMs;

        this.pidX = new PID(Constants.TRANSLATION_KP, Constants.TRANSLATION_KI,
                Constants.TRANSLATION_KD);
        this.pidY = new PID(Constants.TRANSLATION_KP, Constants.TRANSLATION_KI,
                Constants.TRANSLATION_KD);
        this.pidHeading = new PID(Constants.HEADING_KP, Constants.HEADING_KI,
                Constants.HEADING_KD);
    }

    @Override
    public void initialize() {
        pidX.reset();
        pidY.reset();
        pidHeading.reset();
        // Capture on every run so a reused command holds its new starting heading.
        activeTargetHeading = targetHeading == -999
                ? odometry.getHeadingDegrees() : targetHeading;
        startTime = clock.getAsLong();
        lastTime = startTime;
        settling = false;
        finished = false;
        result = CommandResult.RUNNING;
    }

    @Override
    public void execute() {
        if (finished) {
            return;
        }
        long currentTime = clock.getAsLong();

        // Check timeout
        if (timeoutMs > 0 && currentTime - startTime >= TimeUnit.MILLISECONDS.toNanos(timeoutMs)) {
            result = CommandResult.TIMED_OUT;
            finished = true;
            return;
        }

        // Measure the real loop time instead of assuming a fixed interval.
        double dt = (currentTime - lastTime) / 1_000_000_000.0;
        lastTime = currentTime;

        // Update odometry position
        odometry.updatePosition();

        double currentX = odometry.getX();
        double currentY = odometry.getY();
        double currentHeading = odometry.getHeadingDegrees();

        // Calculate errors
        double errorX = targetX - currentX;
        double errorY = targetY - currentY;
        double errorHeading = MathUtils.normalizeAngle(activeTargetHeading - currentHeading);

        // Settling: must stay within tolerance continuously before declaring "arrived".
        boolean withinTolerance =
                Math.abs(errorX) < Constants.POSITION_TOLERANCE
                        && Math.abs(errorY) < Constants.POSITION_TOLERANCE
                        && Math.abs(errorHeading) < Constants.HEADING_TOLERANCE;
        if (withinTolerance) {
            if (!settling) {
                settling = true;
                settleStart = currentTime;
            }
            if (currentTime - settleStart >= TimeUnit.MILLISECONDS.toNanos(Constants.POSITION_SETTLING_MS)) {
                result = CommandResult.SUCCEEDED;
                finished = true;
                return;
            }
            // else: keep running PID below to hold position until settled.
        } else {
            settling = false; // drifted back out, restart the timer
        }

        // PID produces a velocity command in FIELD coordinates.
        double fieldVx = pidX.update(targetX, currentX, dt);
        double fieldVy = pidY.update(targetY, currentY, dt);
        double turn = pidHeading.update(errorHeading, 0.0, dt);

        // Both odometry and drivetrain use +X forward, +Y right and CCW-positive heading.
        double[] robotFrame = DriveMath.rotateToRobotFrame(
                fieldVx, fieldVy, odometry.getHeading());
        double forward = robotFrame[0];
        double strafe = robotFrame[1];

        // Clamp values
        forward = MathUtils.clamp(forward, -1.0, 1.0);
        strafe = MathUtils.clamp(strafe, -1.0, 1.0);
        turn = MathUtils.clamp(turn, -1.0, 1.0);

        // PID output is already conditioned; joystick shaping would distort it.
        drive.driveRaw(forward, strafe, turn);
    }

    @Override
    public CommandResult getResult() {
        return result;
    }

    @Override
    public boolean isFinished() {
        return finished;
    }

    @Override
    public void end(boolean interrupted) {
        if (interrupted) {
            result = CommandResult.INTERRUPTED;
            finished = true;
        }
        drive.stop(); // Always stop motors immediately.
    }

    @Override
    public Map<String, Object> getDiagnostics() {
        Map<String, Object> values = Command.super.getDiagnostics();
        values.put("target X (in)", targetX);
        values.put("target Y (in)", targetY);
        values.put("target heading (deg)", activeTargetHeading);
        values.put("error X (in)", targetX - odometry.getX());
        values.put("error Y (in)", targetY - odometry.getY());
        values.put("error heading (deg)",
                MathUtils.normalizeAngle(activeTargetHeading - odometry.getHeadingDegrees()));
        return values;
    }

    @Override
    public Set<Subsystem> getRequirements() {
        return Collections.singleton(drive);
    }
}
