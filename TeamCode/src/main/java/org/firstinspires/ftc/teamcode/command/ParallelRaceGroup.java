package org.firstinspires.ftc.teamcode.command;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Objects;
import java.util.Set;

import org.firstinspires.ftc.teamcode.subsystem.Subsystem;

/**
 * Runs all commands simultaneously and finishes as soon as ANY one finishes; the rest
 * are interrupted. Handy for "do X until Y happens", e.g. pairing a drive command with a
 * {@link WaitCommand} to enforce a timeout.
 */
public class ParallelRaceGroup implements Command {
    private final List<Command> commands = new ArrayList<>();
    private CommandResult result = CommandResult.RUNNING;
    private boolean[] completed;
    private boolean ended;
    private boolean finished = false;
    private boolean initialized = false;

    public ParallelRaceGroup(Command... commands) {
        addCommands(commands);
    }

    /** Fluent way to append more commands. */
    public ParallelRaceGroup addCommands(Command... toAdd) {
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
                        "ParallelRaceGroup cannot contain the same command more than once");
            }

            for (Subsystem requirement : command.getRequirements()) {
                if (!claimedRequirements.add(requirement)) {
                    throw new IllegalArgumentException(
                            "ParallelRaceGroup commands cannot share subsystem requirement: "
                                    + requirement);
                }
            }
        }
    }

    @Override
    public void initialize() {
        initialized = true;
        finished = commands.isEmpty();
        completed = new boolean[commands.size()];
        ended = false;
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
        boolean timedOut = false;
        for (int i = 0; i < commands.size(); i++) {
            Command command = commands.get(i);
            command.execute();
            completed[i] = command.isFinished();
            if (completed[i]) {
                finished = true;
                timedOut |= command.getResult() == CommandResult.TIMED_OUT;
            }
        }
        if (finished) {
            result = timedOut ? CommandResult.TIMED_OUT : CommandResult.SUCCEEDED;
            endAll(false);
        }
    }

    @Override
    public boolean isFinished() {
        return finished;
    }

    @Override
    public void end(boolean interrupted) {
        if (interrupted && !ended) {
            result = CommandResult.INTERRUPTED;
            finished = true;
            endAll(true);
        }
    }

    private void endAll(boolean interrupted) {
        if (ended || completed == null) {
            return;
        }
        ended = true;
        for (int i = 0; i < commands.size(); i++) {
            commands.get(i).end(interrupted || !completed[i]);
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
