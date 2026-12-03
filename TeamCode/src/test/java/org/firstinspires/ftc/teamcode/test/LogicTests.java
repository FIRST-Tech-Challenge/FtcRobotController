package org.firstinspires.ftc.teamcode.test;

import java.util.Collections;
import java.util.Set;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.command.Command;
import org.firstinspires.ftc.teamcode.command.CommandScheduler;
import org.firstinspires.ftc.teamcode.command.MoveDistanceCommand;
import org.firstinspires.ftc.teamcode.command.MoveSpeedTimeCommand;
import org.firstinspires.ftc.teamcode.command.MoveToPositionCommand;
import org.firstinspires.ftc.teamcode.command.ParallelCommandGroup;
import org.firstinspires.ftc.teamcode.command.ParallelRaceGroup;
import org.firstinspires.ftc.teamcode.command.SequentialCommandGroup;
import org.firstinspires.ftc.teamcode.control.PID;
import org.firstinspires.ftc.teamcode.control.TeleOpController;
import org.firstinspires.ftc.teamcode.hardware.DriveMath;
import org.firstinspires.ftc.teamcode.input.GamepadEx;
import org.firstinspires.ftc.teamcode.input.InputProcessor;
import org.firstinspires.ftc.teamcode.input.Toggle;
import org.firstinspires.ftc.teamcode.sensor.Encoder;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.Subsystem;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

/**
 * Pure-logic test suite. No hardware required — sensors are driven through their
 * test seams ({@link Encoder.TickSource}, a capturing drive subsystem). Also runnable with main().
 */
public class LogicTests {
    private static final double EPSILON = 1e-9;

    public static void main(String[] args) {
        testInputProcessorPreservesSign();
        testMoveDirectionMapping();
        testMoveToPositionRotatesIntoRobotFrame();
        testMoveToPositionUsesShortestHeadingError();
        testEncoderConversionAndDirection();
        testOdometryAxes();
        testOdometryHeadingFromImu();
        testFieldToRobotRotation();
        testPidHandlesZeroDt();
        testSchedulerRejectsNullCommands();
        testSequentialGroupRunsInOrder();
        testParallelGroupWaitsForAll();
        testRaceGroupStopsOnFirst();
        testSchedulerRunsIndependentSubsystemsConcurrently();
        testSchedulerInterruptsOnRequirementConflict();
        testDefaultCommandRunsWhenIdle();
        testGamepadEdgeDetection();
        testToggleLatches();
        testWhenPressedBinding();
        testWhileHeldBinding();

        System.out.println("LogicTests passed");
    }

    private static void testInputProcessorPreservesSign() {
        InputProcessor squared = new InputProcessor(0.0, 2.0);
        assertClose(-0.25, squared.process(-0.5), "negative inputs should stay negative");
        assertClose(0.25, squared.process(0.5), "positive inputs should stay positive");

        InputProcessor fractional = new InputProcessor(0.0, 1.5);
        assertTrue(Double.isFinite(fractional.process(-0.25)), "fractional curves should not produce NaN");
        assertTrue(fractional.process(-0.25) < 0.0, "fractional negative input should stay negative");
    }

    private static void testMoveDirectionMapping() {
        CapturingController controller = new CapturingController();
        DriveSubsystem drive = new DriveSubsystem(controller);

        MoveSpeedTimeCommand forward = new MoveSpeedTimeCommand(drive, 0.5, 1.0, 0.0, 0.0);
        forward.initialize();
        forward.execute();
        assertClose(0.5, controller.forward, "0 degrees should move forward");
        assertClose(0.0, controller.strafe, "0 degrees should not strafe");

        MoveSpeedTimeCommand right = new MoveSpeedTimeCommand(drive, 0.5, 1.0, 90.0, 0.0);
        right.initialize();
        right.execute();
        assertClose(0.0, controller.forward, "90 degrees should not move forward");
        assertClose(0.5, controller.strafe, "90 degrees should strafe right");

        Encoder distance = new Encoder(fixedTicks(0), 1.0);
        MoveDistanceCommand distanceForward = new MoveDistanceCommand(drive, distance, 1.0, 0.0, 0.0, 0);
        distanceForward.initialize();
        distanceForward.execute();
        assertTrue(controller.forward > 0.0, "distance command at 0 degrees should command forward motion");
        assertClose(0.0, controller.strafe, "distance command at 0 degrees should not strafe");
    }

    private static void testMoveToPositionRotatesIntoRobotFrame() {
        CapturingController controller = new CapturingController();
        DriveSubsystem drive = new DriveSubsystem(controller);
        Odometry odometry = zeroOdometry();
        odometry.setPosition(0.0, 0.0, Math.toRadians(90.0)); // facing field -Y

        // Target is straight ahead in the FIELD (+X). With the robot turned 90 deg,
        // reaching it requires a robot-frame strafe, not a robot-frame forward.
        MoveToPositionCommand command = new MoveToPositionCommand(drive, odometry, 10.0, 0.0, 90.0, 0);
        command.initialize();
        command.execute();

        assertClose(0.0, controller.forward, "field-forward target should not drive robot-forward when turned 90 deg");
        assertClose(1.0, controller.strafe, "field-forward target should become robot-right strafe when turned 90 deg");
    }

    private static void testMoveToPositionUsesShortestHeadingError() {
        CapturingController controller = new CapturingController();
        DriveSubsystem drive = new DriveSubsystem(controller);
        Odometry odometry = zeroOdometry();
        odometry.setPosition(0.0, 0.0, Math.toRadians(170.0));

        MoveToPositionCommand command = new MoveToPositionCommand(drive, odometry, 0.0, 0.0, -170.0, 0);
        command.initialize();
        command.execute();

        assertTrue(controller.turn > 0.0, "heading from 170 to -170 should turn through +20 degrees");
    }

    private static void testEncoderConversionAndDirection() {
        Mutable ticks = new Mutable();
        Encoder encoder = new Encoder(ticks, 0.5); // 0.5 inch per tick
        ticks.value = 10;
        assertClose(5.0, encoder.getInches(), "10 ticks * 0.5 should be 5 inches");

        encoder.setReversed(true);
        assertClose(-5.0, encoder.getInches(), "reversed encoder should negate distance");
        assertTrue(encoder.getTicks() == -10, "reversed encoder should negate raw ticks");
    }

    private static void testOdometryAxes() {
        Mutable forward = new Mutable();
        Mutable strafe = new Mutable();
        Odometry odometry = new Odometry(
                new Encoder(forward, 1.0), new Encoder(strafe, 1.0), () -> 0.0);

        forward.value = 1;
        odometry.updatePosition();
        assertClose(1.0, odometry.getX(), "forward pod should update X");
        assertClose(0.0, odometry.getY(), "forward pod should leave Y unchanged");

        strafe.value = 1;
        odometry.updatePosition();
        assertClose(1.0, odometry.getX(), "strafe pod should leave X unchanged");
        assertClose(1.0, odometry.getY(), "strafe pod should update Y");
    }

    private static void testOdometryHeadingFromImu() {
        double[] yaw = {0.0};
        Odometry odometry = new Odometry(
                new Encoder(fixedTicks(0), 1.0), new Encoder(fixedTicks(0), 1.0), () -> yaw[0]);
        yaw[0] = 0.2;
        odometry.updatePosition();
        assertClose(0.2, odometry.getHeading(), "CCW IMU rotation should yield positive heading");
    }

    private static void testFieldToRobotRotation() {
        double[] result = DriveMath.rotateToRobotFrame(1.0, 0.0, Math.toRadians(90.0));
        assertClose(0.0, result[0], "field-forward at 90 deg should map to zero robot-forward");
        assertClose(1.0, result[1], "field-forward at 90 deg should map to robot-right strafe");
    }

    private static void testPidHandlesZeroDt() {
        PID pid = new PID();
        double output = pid.update(1.0, 0.0, 0.0);
        assertTrue(Double.isFinite(output), "PID output should remain finite when dt is zero");
    }

    private static void testSchedulerRejectsNullCommands() {
        boolean thrown = false;
        try {
            new CommandScheduler().schedule(null);
        } catch (NullPointerException expected) {
            thrown = true;
        }
        assertTrue(thrown, "scheduler should reject null commands explicitly");
    }

    private static void testSequentialGroupRunsInOrder() {
        CountingCommand first = new CountingCommand(2);
        CountingCommand second = new CountingCommand(1);
        SequentialCommandGroup group = new SequentialCommandGroup(first, second);

        group.initialize();
        runToCompletion(group);

        assertTrue(group.isFinished(), "sequential group should finish");
        assertTrue(first.endCount == 1 && !first.interrupted, "first command should end normally once");
        assertTrue(second.endCount == 1 && !second.interrupted, "second command should end normally once");
        assertTrue(first.initCount == 1 && second.initCount == 1, "each command should initialize exactly once");
    }

    private static void testParallelGroupWaitsForAll() {
        CountingCommand fast = new CountingCommand(1);
        CountingCommand slow = new CountingCommand(3);
        ParallelCommandGroup group = new ParallelCommandGroup(fast, slow);

        group.initialize();
        runToCompletion(group);

        assertTrue(group.isFinished(), "parallel group should finish when all finish");
        assertTrue(fast.endCount == 1 && !fast.interrupted, "fast command should end normally");
        assertTrue(slow.endCount == 1 && !slow.interrupted, "slow command should end normally");
    }

    private static void testRaceGroupStopsOnFirst() {
        CountingCommand fast = new CountingCommand(1);
        CountingCommand slow = new CountingCommand(5);
        ParallelRaceGroup group = new ParallelRaceGroup(fast, slow);

        group.initialize();
        runToCompletion(group);

        assertTrue(group.isFinished(), "race group should finish when the first finishes");
        assertTrue(fast.endCount == 1 && !fast.interrupted, "winning command should end normally");
        assertTrue(slow.endCount == 1 && slow.interrupted, "losing command should be interrupted");
    }

    private static void testSchedulerRunsIndependentSubsystemsConcurrently() {
        Subsystem a = new Subsystem() {};
        Subsystem b = new Subsystem() {};
        CommandScheduler scheduler = new CommandScheduler();
        CountingCommand ca = new CountingCommand(2, a);
        CountingCommand cb = new CountingCommand(2, b);

        scheduler.schedule(ca);
        scheduler.schedule(cb); // disjoint requirement -> NOT interrupted
        assertTrue(scheduler.isScheduled(ca) && scheduler.isScheduled(cb),
                "independent commands should run concurrently");

        runSchedulerToIdle(scheduler);
        assertTrue(ca.endCount == 1 && !ca.interrupted, "first concurrent command ends normally");
        assertTrue(cb.endCount == 1 && !cb.interrupted, "second concurrent command ends normally");
    }

    private static void testSchedulerInterruptsOnRequirementConflict() {
        Subsystem a = new Subsystem() {};
        CommandScheduler scheduler = new CommandScheduler();
        CountingCommand first = new CountingCommand(100, a);
        CountingCommand second = new CountingCommand(1, a);

        scheduler.schedule(first);
        scheduler.run();
        scheduler.schedule(second); // same requirement -> first interrupted

        assertTrue(first.endCount == 1 && first.interrupted, "first should be interrupted on requirement conflict");
        assertTrue(!scheduler.isScheduled(first) && scheduler.isScheduled(second),
                "second should replace first on the shared subsystem");
    }

    private static void testDefaultCommandRunsWhenIdle() {
        Subsystem a = new Subsystem() {};
        CommandScheduler scheduler = new CommandScheduler();
        CountingCommand def = new CountingCommand(Integer.MAX_VALUE, a); // never finishes
        scheduler.setDefaultCommand(a, def);

        scheduler.run(); // idle -> default scheduled (executes from next run)
        assertTrue(scheduler.isScheduled(def), "default command should be scheduled when subsystem idle");
        scheduler.run();
        assertTrue(def.runs >= 1, "default command should execute while idle");

        CountingCommand action = new CountingCommand(1, a);
        scheduler.schedule(action);
        assertTrue(def.interrupted, "default command should be interrupted by a conflicting command");
        assertTrue(!scheduler.isScheduled(def), "default command should yield while action runs");

        scheduler.run(); // action finishes; subsystem idle -> default resumes
        assertTrue(action.endCount == 1 && !action.interrupted, "action should end normally");
        assertTrue(scheduler.isScheduled(def), "default command should resume after action finishes");
    }

    private static void testGamepadEdgeDetection() {
        Gamepad gamepad = new Gamepad();
        GamepadEx driver = new GamepadEx(gamepad);

        gamepad.a = false;
        driver.readButtons();
        assertTrue(!driver.wasJustPressed(GamepadEx.Button.A), "no press before button goes down");

        gamepad.a = true;
        driver.readButtons();
        assertTrue(driver.wasJustPressed(GamepadEx.Button.A), "rising edge detected on first true");
        assertTrue(driver.isDown(GamepadEx.Button.A), "button reads down while held");

        driver.readButtons(); // still held
        assertTrue(!driver.wasJustPressed(GamepadEx.Button.A), "held button is not a new press");

        gamepad.a = false;
        driver.readButtons();
        assertTrue(driver.wasJustReleased(GamepadEx.Button.A), "falling edge detected on release");
    }

    private static void testToggleLatches() {
        Toggle toggle = new Toggle();
        assertTrue(!toggle.update(false), "no edge keeps state");
        assertTrue(toggle.update(true), "edge flips to true");
        assertTrue(toggle.update(false), "no edge keeps true");
        assertTrue(!toggle.update(true), "next edge flips back to false");
    }

    private static void testWhenPressedBinding() {
        Gamepad gamepad = new Gamepad();
        GamepadEx driver = new GamepadEx(gamepad);
        CommandScheduler scheduler = new CommandScheduler();
        CountingCommand command = new CountingCommand(Integer.MAX_VALUE); // never finishes
        scheduler.whenPressed(driver, GamepadEx.Button.A, command);

        gamepad.a = false;
        scheduler.run();
        assertTrue(!scheduler.isScheduled(command), "binding does not fire without a press");

        gamepad.a = true;
        scheduler.run();
        assertTrue(scheduler.isScheduled(command), "whenPressed schedules the command on the press edge");
    }

    private static void testWhileHeldBinding() {
        Gamepad gamepad = new Gamepad();
        GamepadEx driver = new GamepadEx(gamepad);
        CommandScheduler scheduler = new CommandScheduler();
        CountingCommand command = new CountingCommand(Integer.MAX_VALUE);
        scheduler.whileHeld(driver, GamepadEx.Button.B, command);

        gamepad.b = true;
        scheduler.run();
        assertTrue(scheduler.isScheduled(command), "whileHeld schedules while held");

        gamepad.b = false;
        scheduler.run();
        assertTrue(!scheduler.isScheduled(command), "whileHeld cancels on release");
    }

    // ---- helpers ----

    private static void runToCompletion(Command command) {
        int guard = 0;
        while (!command.isFinished() && guard++ < 1000) {
            command.execute();
        }
    }

    private static void runSchedulerToIdle(CommandScheduler scheduler) {
        int guard = 0;
        while (scheduler.isAnyRunning() && guard++ < 1000) {
            scheduler.run();
        }
    }

    private static Odometry zeroOdometry() {
        return new Odometry(new Encoder(fixedTicks(0), 1.0),
                new Encoder(fixedTicks(0), 1.0),
                () -> 0.0);
    }

    private static Encoder.TickSource fixedTicks(int ticks) {
        return () -> ticks;
    }

    private static void assertClose(double expected, double actual, String message) {
        if (Math.abs(expected - actual) > EPSILON) {
            throw new AssertionError(message + " expected=" + expected + " actual=" + actual);
        }
    }

    private static void assertTrue(boolean condition, String message) {
        if (!condition) {
            throw new AssertionError(message);
        }
    }

    /** Mutable tick source for simulating encoders in tests. */
    private static final class Mutable implements Encoder.TickSource {
        int value;

        @Override
        public int getTicks() {
            return value;
        }
    }

    /** Captures the last drive command without touching hardware. */
    private static final class CapturingController extends TeleOpController {
        double forward;
        double strafe;
        double turn;

        CapturingController() {
            super(0.0, 1.0);
        }

        @Override
        public double[] update(double forwardInput, double strafeInput, double turnInput) {
            capture(forwardInput, strafeInput, turnInput);
            return super.update(forwardInput, strafeInput, turnInput);
        }

        @Override
        public double[] updateRaw(double forwardInput, double strafeInput, double turnInput) {
            capture(forwardInput, strafeInput, turnInput);
            return super.updateRaw(forwardInput, strafeInput, turnInput);
        }

        private void capture(double forwardInput, double strafeInput, double turnInput) {
            this.forward = MathUtils.clamp(forwardInput, -1.0, 1.0);
            this.strafe = MathUtils.clamp(strafeInput, -1.0, 1.0);
            this.turn = MathUtils.clamp(turnInput, -1.0, 1.0);
        }
    }

    /** Command that finishes after a fixed number of execute() calls; records lifecycle. */
    private static final class CountingCommand implements Command {
        final int finishAfter;
        final Subsystem requirement;
        int initCount;
        int endCount;
        int runs;
        boolean interrupted;

        CountingCommand(int finishAfter) {
            this(finishAfter, null);
        }

        CountingCommand(int finishAfter, Subsystem requirement) {
            this.finishAfter = finishAfter;
            this.requirement = requirement;
        }

        @Override
        public void initialize() {
            initCount++;
            runs = 0;
        }

        @Override
        public void execute() {
            runs++;
        }

        @Override
        public boolean isFinished() {
            return runs >= finishAfter;
        }

        @Override
        public void end(boolean interrupted) {
            endCount++;
            this.interrupted = interrupted;
        }

        @Override
        public Set<Subsystem> getRequirements() {
            return requirement == null ? Collections.emptySet() : Collections.singleton(requirement);
        }
    }
}
