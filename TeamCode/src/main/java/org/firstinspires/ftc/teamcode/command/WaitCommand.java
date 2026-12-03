package org.firstinspires.ftc.teamcode.command;

import java.util.Objects;
import java.util.function.LongSupplier;

/**
 * Does nothing for a fixed duration, then finishes. Useful as a pause inside a
 * {@link SequentialCommandGroup} or as a timeout inside a {@link ParallelRaceGroup}.
 */
public class WaitCommand implements Command {
    private final LongSupplier clock;
    private CommandResult result = CommandResult.RUNNING;
    private final long durationNanos;
    private long startTime;
    private boolean finished = false;

    /** @param seconds how long to wait. */
    public WaitCommand(double seconds) {
        this(seconds, System::nanoTime);
    }

    /** Clock must return monotonic nanoseconds; injectable for deterministic tests. */
    public WaitCommand(double seconds, LongSupplier clock) {
        this.clock = Objects.requireNonNull(clock, "clock");
        this.durationNanos = (long) (seconds * 1_000_000_000.0);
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
        if (clock.getAsLong() - startTime >= durationNanos) {
            result = CommandResult.SUCCEEDED;
            finished = true;
        }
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
        // Nothing to clean up.
    }
}
