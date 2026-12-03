package org.firstinspires.ftc.teamcode.command;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;

import org.firstinspires.ftc.teamcode.subsystem.Subsystem;

/**
 * Runs commands in order. By default, a timeout stops the sequence before the next step.
 * Itself a {@link Command}, so it can be scheduled or nested inside other groups.
 */
public class SequentialCommandGroup implements Command {
    private final List<Command> commands = new ArrayList<>();
    public enum TimeoutPolicy { STOP, CONTINUE }

    private final TimeoutPolicy timeoutPolicy;
    private CommandResult result = CommandResult.RUNNING;
    private boolean timedOut;
    private int index = -1;
    private boolean finished = false;
    private boolean initialized = false;

    public SequentialCommandGroup(Command... commands) {
        this(TimeoutPolicy.STOP, commands);
    }

    /** STOP prevents later actions from starting when a child times out. */
    public SequentialCommandGroup(TimeoutPolicy timeoutPolicy, Command... commands) {
        this.timeoutPolicy = Objects.requireNonNull(timeoutPolicy, "timeoutPolicy");
        addCommands(commands);
    }

    /** Fluent way to append more commands. */
    public SequentialCommandGroup addCommands(Command... toAdd) {
        if (initialized) {
            throw new IllegalStateException("cannot add commands after the group is initialized");
        }
        Objects.requireNonNull(toAdd, "commands cannot be null");
        for (Command command : Arrays.asList(toAdd)) {
            commands.add(Objects.requireNonNull(command, "sequential command cannot be null"));
        }
        return this;
    }

    @Override
    public void initialize() {
        initialized = true;
        index = -1;
        finished = false;
        timedOut = false;
        result = CommandResult.RUNNING;
        advance();
    }

    private void advance() {
        index++;
        if (index >= commands.size()) {
            finished = true;
            result = timedOut ? CommandResult.TIMED_OUT : CommandResult.SUCCEEDED;
            return;
        }
        commands.get(index).initialize();
    }

    @Override
    public void execute() {
        if (finished || index < 0 || index >= commands.size()) {
            return;
        }
        Command current = commands.get(index);
        current.execute();
        if (current.isFinished()) {
            current.end(false);
            if (current.getResult() == CommandResult.TIMED_OUT) {
                timedOut = true;
                if (timeoutPolicy == TimeoutPolicy.STOP) {
                    result = CommandResult.TIMED_OUT;
                    finished = true;
                    return;
                }
            }
            advance();
        }
    }

    @Override
    public boolean isFinished() {
        return finished;
    }

    @Override
    public void end(boolean interrupted) {
        if (interrupted && !finished && index >= 0 && index < commands.size()) {
            result = CommandResult.INTERRUPTED;
            finished = true;
            commands.get(index).end(true);
        }
    }

    @Override
    public CommandResult getResult() {
        return result;
    }

    @Override
    public Map<String, Object> getDiagnostics() {
        Map<String, Object> values = Command.super.getDiagnostics();
        values.put("sequence step", Math.min(index + 1, commands.size()) + "/" + commands.size());
        if (!commands.isEmpty() && index >= 0) {
            Command current = commands.get(Math.min(index, commands.size() - 1));
            for (Map.Entry<String, Object> entry : current.getDiagnostics().entrySet()) {
                values.put("step " + entry.getKey(), entry.getValue());
            }
        }
        return values;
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
