package org.firstinspires.ftc.teamcode.command;

import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Set;

import org.firstinspires.ftc.teamcode.subsystem.Subsystem;

/**
 * FTC SDK Style Command Interface
 *
 * Base interface for all robot commands following the FTC command-based programming paradigm.
 * Commands represent discrete actions that the robot can perform (move, rotate, pickup, etc).
 *
 * Execution flow:
 *   1. initialize() - called once when command starts
 *   2. execute()    - called repeatedly in scheduler loop
 *   3. isFinished() - checked each loop to determine if command is done
 *   4. end()        - called once when command finishes or is interrupted
 *
 * Example:
 *   Command moveCmd = new MoveDistanceCommand(controller, potentiometer, 24.0, 0, 0, 5000);
 *   scheduler.schedule(moveCmd);
 *
 *   while (opModeIsActive()) {
 *       scheduler.run(); // calls initialize -> execute -> isFinished -> end
 *   }
 */
public interface Command {

    /**
     * Initialize the command when it is first scheduled.
     * Called ONCE at the beginning of command execution.
     *
     * Use this to:
     * - Set initial state variables
     * - Reset sensors
     * - Calculate target values
     */
    void initialize();

    /**
     * Execute the command logic.
     * Called REPEATEDLY in the OpMode loop (typically every 10-50ms).
     *
     * This method should:
     * - Calculate motor powers based on sensors/state
     * - Send commands to motors
     * - Update internal state
     * - NOT block or use Thread.sleep()
     */
    void execute();

    /**
     * Check if command execution is finished.
     * Called REPEATEDLY in the OpMode loop until returns true.
     *
     * Return true when:
     * - Goal is achieved (e.g., distance traveled, position reached)
     * - Timeout occurs
     * - Error state is detected
     *
     * @return true if command is finished, false to continue executing
     */
    boolean isFinished();

    /**
     * Called when command ends (either naturally or interrupted).
     * Called ONCE when isFinished() returns true or command is cancelled.
     *
     * Use this to:
     * - Stop motors (set power to 0)
     * - Save final state
     * - Log telemetry
     * - Cleanup resources
     *
     * @param interrupted true if command was cancelled (end() called before isFinished())
     *                   false if command finished naturally
     */
    void end(boolean interrupted);

    /** Completion reason. Stateful commands override this to report timeout/cancellation. */
    default CommandResult getResult() {
        return isFinished() ? CommandResult.SUCCEEDED : CommandResult.RUNNING;
    }

    /** Snapshot for driver-station telemetry; keys include units where applicable. */
    default Map<String, Object> getDiagnostics() {
        Map<String, Object> values = new LinkedHashMap<>();
        values.put("command", getClass().getSimpleName());
        values.put("result", getResult());
        return values;
    }

    /**
     * Subsystems this command needs exclusive access to.
     *
     * <p>The {@link CommandScheduler} uses these to arbitrate ownership: scheduling a command
     * that requires a subsystem already in use interrupts the command currently using it.
     * Commands that touch no subsystem (waits, instant actions) can leave the default empty set.
     *
     * @return the required subsystems (default: none)
     */
    default Set<Subsystem> getRequirements() {
        return Collections.emptySet();
    }
}
