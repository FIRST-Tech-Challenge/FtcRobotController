package org.firstinspires.ftc.teamcode.command;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Objects;
import java.util.Set;

import org.firstinspires.ftc.teamcode.subsystem.Subsystem;

/**
 * Runs all commands simultaneously. Finishes when EVERY command has finished.
 * Itself a {@link Command}, so it can be scheduled or nested inside other groups.
 */
public class ParallelCommandGroup implements Command {
    private final List<Command> commands = new ArrayList<>();
    private CommandResult result = CommandResult.RUNNING;
    private boolean timedOut;
    private boolean[] done;
    private boolean finished = false;
    private boolean initialized = false;

    public ParallelCommandGroup(Command... commands) {
        addCommands(commands);
    }

    /** Fluent way to append more commands. */
    public ParallelCommandGroup addCommands(Command... toAdd) {
        if (initialized) {
            throw new IllegalStateException("cannot add commands after the group is initialized");
        }
        Objects.requireNonNull(toAdd, "commands cannot be null");
        List<Command> candidates = Arrays.asList(toAdd);
        validateCanAdd(candidates);
        commands.addAll(candidates);
        return this;
    }

    private void validateCanAdd(List<Command> candidates) {
        Set<Command> seenCommands = new HashSet<>(commands);
        Set<Subsystem> claimedRequirements = getRequirements();

        for (Command command : candidates) {
            Objects.requireNonNull(command, "parallel command cannot be null");
            if (!seenCommands.add(command)) {
                throw new IllegalArgumentException(
                        "ParallelCommandGroup cannot contain the same command more than once");
            }

            for (Subsystem requirement : command.getRequirements()) {
                if (!claimedRequirements.add(requirement)) {
                    throw new IllegalArgumentException(
                            "ParallelCommandGroup commands cannot share subsystem requirement: "
                                    + requirement);
                }
            }
        }
    }

    @Override
    public void initialize() {
        initialized = true;
        done = new boolean[commands.size()];
        finished = commands.isEmpty();
        timedOut = false;
        result = finished ? CommandResult.SUCCEEDED : CommandResult.RUNNING;
        for (Command command : commands) {
            command.initialize();
        }
    }

    @Override
    public void execute() {
        if (finished) {
            return;
        }
        boolean allDone = true;
        for (int i = 0; i < commands.size(); i++) {
            if (done[i]) {
                continue;
            }
            Command command = commands.get(i);
            command.execute();
            if (command.isFinished()) {
                command.end(false);
                timedOut |= command.getResult() == CommandResult.TIMED_OUT;
                done[i] = true;
            } else {
                allDone = false;
            }
        }
        if (allDone) {
            finished = true;
            result = timedOut ? CommandResult.TIMED_OUT : CommandResult.SUCCEEDED;
        }
    }

    @Override
    public boolean isFinished() {
        return finished;
    }

    @Override
    public void end(boolean interrupted) {
        if (!interrupted || done == null) {
            return;
        }
        result = CommandResult.INTERRUPTED;
        finished = true;
        for (int i = 0; i < commands.size(); i++) {
            if (!done[i]) {
                done[i] = true;
                commands.get(i).end(true);
            }
        }
    }

    @Override
    public CommandResult getResult() {
        return result;
    }

    @Override
    public Set<Subsystem> getRequirements() {
        Set<Subsystem> requirements = new HashSet<>();
        for (Command command : commands) {
            requirements.addAll(command.getRequirements());
        }
        return requirements;
    }
}
