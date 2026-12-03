package org.firstinspires.ftc.teamcode.command;

import java.util.Collections;
import java.util.Objects;
import java.util.Set;
import java.util.function.LongSupplier;

import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.Subsystem;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

/**
 * Command to move robot at a specified speed for a given time.
 * FTC SDK style command implementation.
 */
public class MoveSpeedTimeCommand implements Command {
    private final LongSupplier clock;
    private CommandResult result = CommandResult.RUNNING;
    private DriveSubsystem drive;
    private double speed;
    private double time;
    private double direction;
    private double turn;

    private long startTime;
    private long durationNanos;
    private boolean finished = false;

    /**
     * Constructor for MoveSpeedTimeCommand.
     * @param drive drive subsystem for motor output
     * @param speed movement speed (0.0 to 1.0)
     * @param time time to move in seconds
     * @param direction direction to move (0-360 degrees, 0=forward, 90=right, 180=backward, 270=left)
     * @param turn turn speed while moving (-1.0 to 1.0, positive = counter-clockwise)
     */
    public MoveSpeedTimeCommand(DriveSubsystem drive, double speed, double time,
                               double direction, double turn) {
        this(drive, speed, time, direction, turn, System::nanoTime);
    }

    /** Clock must return monotonic nanoseconds; injectable for deterministic tests. */
    public MoveSpeedTimeCommand(DriveSubsystem drive, double speed, double time,
                               double direction, double turn, LongSupplier clock) {
        this.clock = Objects.requireNonNull(clock, "clock");
        this.drive = drive;
        this.speed = MathUtils.clamp(speed, 0.0, 1.0);
        this.time = time;
        this.direction = direction;
        this.turn = MathUtils.clamp(turn, -1.0, 1.0);
        this.durationNanos = (long) (time * 1_000_000_000.0);
    }

    @Override
    public void initialize() {
        startTime = clock.getAsLong();
        finished = false;
        result = CommandResult.RUNNING;
    }

    @Override
    public void execute() {
        if (finished) {
            return;
        }
        long currentTime = clock.getAsLong();

        // Check if time elapsed
        if (currentTime - startTime >= durationNanos) {
            result = CommandResult.SUCCEEDED;
            finished = true;
            return;
        }

        // Calculate x and y components based on direction
        double directionRad = Math.toRadians(direction);
        double forward = Math.cos(directionRad) * speed;
        double strafe = Math.sin(directionRad) * speed;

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
    public Set<Subsystem> getRequirements() {
        return Collections.singleton(drive);
    }
}
