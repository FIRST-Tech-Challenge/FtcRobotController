package org.firstinspires.ftc.teamcode.command;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Deque;
import java.util.Iterator;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;

import org.firstinspires.ftc.teamcode.input.GamepadEx;
import org.firstinspires.ftc.teamcode.subsystem.Subsystem;

/**
 * Multi-subsystem command scheduler (WPILib / FTCLib style).
 *
 * <p>Runs any number of commands concurrently. Each command declares the subsystems it
 * {@link Command#getRequirements() requires}; the scheduler guarantees a subsystem is owned by
 * at most one command at a time. Scheduling a command that requires a busy subsystem interrupts
 * whatever was using it. Commands with disjoint requirements run side by side — that's what lets
 * a drive command and a mechanism command run at the same time.
 *
 * <p>Each {@link #run()}:
 * <ol>
 *   <li>calls {@code periodic()} on every registered subsystem,</li>
 *   <li>executes every scheduled command and removes the finished ones,</li>
 *   <li>schedules the default command of any subsystem that is currently idle.</li>
 * </ol>
 *
 * <p>Typical usage:
 * <pre>
 *   CommandScheduler scheduler = new CommandScheduler();
 *   scheduler.setDefaultCommand(drive, new DefaultDriveCommand(drive, gamepad1));
 *   while (opModeIsActive()) {
 *       if (gamepad1.a) scheduler.schedule(new SomeActionCommand(...));
 *       scheduler.run();
 *   }
 * </pre>
 */
public class CommandScheduler {
    private final List<Command> scheduled = new ArrayList<>();
    private final Set<Subsystem> registered = new LinkedHashSet<>();
    private final Map<Subsystem, Command> defaultCommands = new LinkedHashMap<>();
    private final List<Binding> bindings = new ArrayList<>();
    private final Set<GamepadEx> bindingGamepads = new LinkedHashSet<>();
    private final Deque<Mutation> pendingMutations = new ArrayDeque<>();
    private boolean inRunLoop = false;
    private boolean applyingMutations = false;

    private enum BindType { PRESSED, HELD }

    private enum MutationType { SCHEDULE, SCHEDULE_DEFAULT, CANCEL, CANCEL_ALL }

    private static final class Mutation {
        final MutationType type;
        final Command command;

        Mutation(MutationType type, Command command) {
            this.type = type;
            this.command = command;
        }
    }

    private static final class Binding {
        final GamepadEx gamepad;
        final GamepadEx.Button button;
        final BindType type;
        final Command command;

        Binding(GamepadEx gamepad, GamepadEx.Button button, BindType type, Command command) {
            this.gamepad = gamepad;
            this.button = button;
            this.type = type;
            this.command = command;
        }
    }

    /** Registers subsystems so their {@code periodic()} runs every loop. */
    public void register(Subsystem... subsystems) {
        for (Subsystem subsystem : subsystems) {
            if (subsystem != null) {
                registered.add(subsystem);
            }
        }
    }

    /**
     * Sets the command that runs whenever {@code subsystem} is otherwise idle (e.g. joystick
     * driving for the drivetrain). Also registers the subsystem.
     */
    public void setDefaultCommand(Subsystem subsystem, Command command) {
        Objects.requireNonNull(subsystem, "subsystem cannot be null");
        Objects.requireNonNull(command, "command cannot be null");
        if (!command.getRequirements().contains(subsystem)) {
            throw new IllegalArgumentException(
                    "default command must require the subsystem it is registered for");
        }
        registered.add(subsystem);
        defaultCommands.put(subsystem, command);
    }

    /**
     * Schedules a command. Any running command sharing a required subsystem is interrupted
     * ({@code end(true)}). Outside {@link #run()}, the new command's {@code initialize()} runs before
     * this method returns. Requests made from a command callback during {@code run()} are deferred to
     * the next safe point so the scheduled-command list is never modified while it is being iterated.
     *
     * @param command the command to schedule (cannot be null)
     */
    public void schedule(Command command) {
        Objects.requireNonNull(command, "command cannot be null");
        pendingMutations.addLast(new Mutation(MutationType.SCHEDULE, command));
        applyMutationsIfSafe();
    }

    private void scheduleNow(Command command) {
        if (scheduled.contains(command)) {
            return; // already running
        }

        Set<Subsystem> requirements = command.getRequirements();
        if (!requirements.isEmpty()) {
            List<Command> interrupted = new ArrayList<>();
            for (Command running : scheduled) {
                if (!Collections.disjoint(running.getRequirements(), requirements)) {
                    interrupted.add(running);
                }
            }
            // Remove every conflicting owner before invoking user code in end(). Any scheduler
            // mutations requested by end() are queued behind this scheduling operation.
            scheduled.removeAll(interrupted);
            for (Command running : interrupted) {
                running.end(true);
            }
        }

        command.initialize();
        scheduled.add(command);
    }

    /**
     * Schedules {@code command} once each time {@code button} is pressed (rising edge).
     * The scheduler polls the gamepad for you each {@link #run()}.
     */
    public void whenPressed(GamepadEx gamepad, GamepadEx.Button button, Command command) {
        addBinding(gamepad, button, BindType.PRESSED, command);
    }

    /**
     * Schedules {@code command} while {@code button} is held: scheduled on press, cancelled on
     * release. Good for "run this mechanism as long as I hold the trigger".
     */
    public void whileHeld(GamepadEx gamepad, GamepadEx.Button button, Command command) {
        addBinding(gamepad, button, BindType.HELD, command);
    }

    private void addBinding(GamepadEx gamepad, GamepadEx.Button button, BindType type, Command command) {
        Objects.requireNonNull(gamepad, "gamepad cannot be null");
        Objects.requireNonNull(command, "command cannot be null");
        bindings.add(new Binding(gamepad, button, type, command));
        bindingGamepads.add(gamepad);
    }

    /**
     * Processes one loop iteration. Call this every OpMode loop.
     */
    public void run() {
        if (inRunLoop) {
            throw new IllegalStateException("CommandScheduler.run() cannot be called recursively");
        }

        inRunLoop = true;
        try {
            // 0. Poll bound gamepads and fire button bindings.
            for (GamepadEx gamepad : bindingGamepads) {
                gamepad.readButtons();
            }
            for (Binding binding : bindings) {
                switch (binding.type) {
                    case PRESSED:
                        if (binding.gamepad.wasJustPressed(binding.button)) {
                            schedule(binding.command);
                        }
                        break;
                    case HELD:
                        if (binding.gamepad.wasJustPressed(binding.button)) {
                            schedule(binding.command);
                        } else if (binding.gamepad.wasJustReleased(binding.button)) {
                            cancel(binding.command);
                        }
                        break;
                    default:
                        break;
                }
            }
            // Bound commands should retain the old behavior of starting in the same loop.
            applyPendingMutations();

            // 1. Subsystem periodic work.
            for (Subsystem subsystem : registered) {
                subsystem.periodic();
            }
            // Likewise, periodic() requests take effect before command execution begins.
            applyPendingMutations();

            // 2. Run scheduled commands; remove the finished ones. Calls to schedule/cancel from
            // execute(), isFinished(), or end() remain queued until this iteration is complete.
            for (Iterator<Command> it = scheduled.iterator(); it.hasNext(); ) {
                Command command = it.next();
                if (hasPendingCancellation(command)) {
                    continue;
                }
                command.execute();
                if (hasPendingCancellation(command)) {
                    continue;
                }
                if (command.isFinished()) {
                    it.remove();
                    command.end(false);
                }
            }
            applyPendingMutations();

            // 3. Fill idle subsystems with their default command.
            for (Subsystem subsystem : registered) {
                Command defaultCommand = defaultCommands.get(subsystem);
                if (defaultCommand != null && !isSubsystemBusy(subsystem)
                        && !scheduled.contains(defaultCommand)) {
                    pendingMutations.addLast(
                            new Mutation(MutationType.SCHEDULE_DEFAULT, defaultCommand));
                }
            }
            applyPendingMutations();
        } finally {
            inRunLoop = false;
            // If a lifecycle callback threw after queuing work, leave the scheduler in a stable
            // state and honor any mutations requested before the exception propagated.
            applyMutationsIfSafe();
        }
    }

    private boolean isSubsystemBusy(Subsystem subsystem) {
        for (Command command : scheduled) {
            if (command.getRequirements().contains(subsystem)) {
                return true;
            }
        }
        return false;
    }

    /** A queued cancel wins over another execute/isFinished call in the current iteration. */
    private boolean hasPendingCancellation(Command command) {
        for (Mutation mutation : pendingMutations) {
            if (mutation.type == MutationType.CANCEL_ALL
                    || (mutation.type == MutationType.CANCEL && mutation.command == command)) {
                return true;
            }
        }
        return false;
    }

    /** Cancels a specific command if scheduled, calling {@code end(true)}. */
    public void cancel(Command command) {
        Objects.requireNonNull(command, "command cannot be null");
        pendingMutations.addLast(new Mutation(MutationType.CANCEL, command));
        applyMutationsIfSafe();
    }

    private void cancelNow(Command command) {
        if (scheduled.remove(command)) {
            command.end(true);
        }
    }

    /**
     * Cancels every scheduled command. Scheduling requests made by interruption callbacks are
     * discarded; default commands may resume on the next {@link #run()}.
     */
    public void cancelAll() {
        pendingMutations.addLast(new Mutation(MutationType.CANCEL_ALL, null));
        applyMutationsIfSafe();
    }

    private void cancelAllNow() {
        List<Command> interrupted = new ArrayList<>(scheduled);
        scheduled.clear();
        RuntimeException failure = null;
        try {
            for (Command command : interrupted) {
                try {
                    command.end(true);
                } catch (RuntimeException exception) {
                    if (failure == null) {
                        failure = exception;
                    } else if (failure != exception) {
                        failure.addSuppressed(exception);
                    }
                }
            }
        } finally {
            // Discard restart requests even when an interruption callback fails.
            pendingMutations.clear();
        }
        if (failure != null) {
            throw failure;
        }
    }

    /** Applies a public mutation immediately unless a run-loop iteration or callback is active. */
    private void applyMutationsIfSafe() {
        if (!inRunLoop && !applyingMutations) {
            applyPendingMutations();
        }
    }

    /** Drains mutations in request order. Call only at scheduler-owned safe points. */
    private void applyPendingMutations() {
        if (applyingMutations) {
            return;
        }

        applyingMutations = true;
        try {
            while (!pendingMutations.isEmpty()) {
                Mutation mutation = pendingMutations.removeFirst();
                switch (mutation.type) {
                    case SCHEDULE:
                        scheduleNow(mutation.command);
                        break;
                    case SCHEDULE_DEFAULT:
                        // Check at application time: earlier defaults in this batch may have
                        // claimed requirements. A default must never interrupt an active owner.
                        boolean allIdle = true;
                        for (Subsystem requirement : mutation.command.getRequirements()) {
                            if (isSubsystemBusy(requirement)) {
                                allIdle = false;
                                break;
                            }
                        }
                        if (allIdle) {
                            scheduleNow(mutation.command);
                        }
                        break;
                    case CANCEL:
                        cancelNow(mutation.command);
                        break;
                    case CANCEL_ALL:
                        cancelAllNow();
                        break;
                    default:
                        throw new AssertionError("Unknown scheduler mutation: " + mutation.type);
                }
            }
        } finally {
            applyingMutations = false;
        }
    }

    /** @return true if the given command is currently scheduled. */
    public boolean isScheduled(Command command) {
        return scheduled.contains(command);
    }

    /** Snapshot for diagnostics; callers cannot mutate the scheduler. */
    public List<Command> getScheduledCommands() {
        return Collections.unmodifiableList(new ArrayList<>(scheduled));
    }

    /** @return true if any command is scheduled. */
    public boolean isAnyRunning() {
        return !scheduled.isEmpty();
    }
}
