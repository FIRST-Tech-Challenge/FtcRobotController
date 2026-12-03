package org.firstinspires.ftc.teamcode.command;

import java.util.concurrent.TimeUnit;
import java.util.function.LongSupplier;
import org.firstinspires.ftc.teamcode.control.TeleOpController;
import org.firstinspires.ftc.teamcode.sensor.Encoder;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.LoopDiagnostics;
import org.junit.Test;
import static org.junit.Assert.*;

public class CommandTimingTest {
    @Test
    public void waitUsesNanosecondsAndCanBeReusedAcrossClockWrap() {
        FakeClock clock = new FakeClock();
        clock.now = Long.MAX_VALUE - 100_000;
        WaitCommand wait = new WaitCommand(0.0005, clock);
        wait.initialize();
        clock.now += 499_999;
        wait.execute();
        assertFalse(wait.isFinished());
        clock.now++;
        wait.execute();
        assertEquals(CommandResult.SUCCEEDED, wait.getResult());
        wait.initialize();
        wait.execute();
        assertEquals(CommandResult.RUNNING, wait.getResult());
        wait.end(true);
        assertEquals(CommandResult.INTERRUPTED, wait.getResult());
    }

    @Test
    public void timedDriveStopsAtDurationAndReportsSuccess() {
        FakeClock clock = new FakeClock();
        RecordingDrive drive = new RecordingDrive();
        MoveSpeedTimeCommand move = new MoveSpeedTimeCommand(drive, .5, .1, 0, 0, clock);
        CommandScheduler scheduler = new CommandScheduler();
        scheduler.schedule(move);
        scheduler.run();
        assertEquals(.5, drive.power, 0.0);
        clock.advanceMs(100);
        scheduler.run();
        assertEquals(CommandResult.SUCCEEDED, move.getResult());
        assertEquals(0.0, drive.power, 0.0);
        assertFalse(scheduler.isAnyRunning());
    }

    @Test
    public void distanceTimeoutStopsSequenceBeforeNextAction() {
        FakeClock clock = new FakeClock();
        RecordingDrive drive = new RecordingDrive();
        MoveDistanceCommand move = distance(drive, clock, 100);
        boolean[] nextRan = {false};
        SequentialCommandGroup sequence = new SequentialCommandGroup(move,
                new InstantCommand(() -> nextRan[0] = true));
        CommandScheduler scheduler = new CommandScheduler();
        scheduler.schedule(sequence);
        clock.advanceMs(99);
        scheduler.run();
        assertTrue(drive.power > 0);
        clock.advanceMs(1);
        scheduler.run();
        assertEquals(CommandResult.TIMED_OUT, move.getResult());
        assertEquals(CommandResult.TIMED_OUT, sequence.getResult());
        assertFalse(nextRan[0]);
        assertFalse(scheduler.isAnyRunning());
        assertEquals(0.0, drive.power, 0.0);
        assertEquals(CommandResult.TIMED_OUT, sequence.getDiagnostics().get("step result"));
    }

    @Test
    public void continuePolicyRunsNextActionButPreservesTimeoutResult() {
        FakeClock clock = new FakeClock();
        boolean[] nextRan = {false};
        SequentialCommandGroup sequence = new SequentialCommandGroup(
                SequentialCommandGroup.TimeoutPolicy.CONTINUE,
                distance(new RecordingDrive(), clock, 100),
                new InstantCommand(() -> nextRan[0] = true));
        sequence.initialize();
        clock.advanceMs(100);
        sequence.execute();
        assertTrue(nextRan[0]);
        sequence.execute();
        assertEquals(CommandResult.TIMED_OUT, sequence.getResult());
        sequence.initialize();
        assertEquals(CommandResult.RUNNING, sequence.getResult());
    }

    @Test
    public void zeroTimeoutAllowsDistanceToFinishFromEncoderFeedback() {
        FakeClock clock = new FakeClock();
        int[] ticks = {0};
        MoveDistanceCommand move = new MoveDistanceCommand(new RecordingDrive(),
                new Encoder(() -> ticks[0], 1), 10, 0, 0, 0, clock);
        move.initialize();
        clock.advanceMs(100_000);
        move.execute();
        assertEquals(CommandResult.RUNNING, move.getResult());
        ticks[0] = 10;
        move.execute();
        assertEquals(CommandResult.SUCCEEDED, move.getResult());
    }

    @Test
    public void poseMustRemainWithinToleranceForFullSettlingTime() {
        FakeClock clock = new FakeClock();
        clock.now = -10_000_000_000L;
        Odometry odo = odometry();
        MoveToPositionCommand move = new MoveToPositionCommand(new RecordingDrive(),
                odo, 0, 0, 0, 0, clock);
        move.initialize();
        move.execute();
        clock.advanceMs(Constants.POSITION_SETTLING_MS - 1);
        move.execute();
        assertFalse(move.isFinished());
        odo.setPosition(10, 0, 0);
        move.execute();
        odo.setPosition(0, 0, 0);
        move.execute();
        clock.advanceMs(Constants.POSITION_SETTLING_MS - 1);
        move.execute();
        assertFalse(move.isFinished());
        clock.advanceMs(1);
        move.execute();
        assertEquals(CommandResult.SUCCEEDED, move.getResult());
    }

    @Test
    public void poseTimeoutIsDifferentFromArrivalAndDiagnosticsShowErrors() {
        FakeClock clock = new FakeClock();
        Odometry odo = odometry();
        MoveToPositionCommand move = new MoveToPositionCommand(new RecordingDrive(),
                odo, 10, 20, 90, 100, clock);
        move.initialize();
        assertEquals(10.0, (Double) move.getDiagnostics().get("error X (in)"), 0.0);
        assertEquals(20.0, (Double) move.getDiagnostics().get("error Y (in)"), 0.0);
        clock.advanceMs(100);
        move.execute();
        assertEquals(CommandResult.TIMED_OUT, move.getResult());
        move.initialize();
        assertEquals(CommandResult.RUNNING, move.getResult());
        move.end(true);
        assertEquals(CommandResult.INTERRUPTED, move.getResult());
    }

    @Test
    public void nestedParallelGroupsPropagateMotionTimeout() {
        for (boolean race : new boolean[] {false, true}) {
            FakeClock clock = new FakeClock();
            Command motion = distance(new RecordingDrive(), clock, 100);
            WaitCommand wait = new WaitCommand(race ? 10 : 0, clock);
            Command parallel = race ? new ParallelRaceGroup(motion, wait)
                    : new ParallelCommandGroup(motion, wait);
            boolean[] nextRan = {false};
            SequentialCommandGroup sequence = new SequentialCommandGroup(parallel,
                    new InstantCommand(() -> nextRan[0] = true));
            sequence.initialize();
            clock.advanceMs(100);
            sequence.execute();
            assertEquals(CommandResult.TIMED_OUT, sequence.getResult());
            assertFalse(nextRan[0]);
            if (race) assertEquals(CommandResult.INTERRUPTED, wait.getResult());
        }
    }

    @Test
    public void loopDiagnosticsDistinguishWorkFromFullLoopPeriod() {
        FakeClock clock = new FakeClock();
        LoopDiagnostics loop = new LoopDiagnostics(clock);
        loop.begin();
        clock.advanceMs(5);
        assertEquals(5.0, loop.getWorkMs(), 0.0);
        clock.advanceMs(15);
        loop.begin();
        assertEquals(20.0, loop.getPeriodMs(), 0.0);
        assertEquals(0.0, loop.getWorkMs(), 0.0);
    }

    private static MoveDistanceCommand distance(RecordingDrive drive, FakeClock clock, long timeout) {
        return new MoveDistanceCommand(drive, new Encoder(() -> 0, 1), 10, 0, 0, timeout, clock);
    }

    private static Odometry odometry() {
        return new Odometry(new Encoder(() -> 0, 1), new Encoder(() -> 0, 1), () -> 0.0);
    }

    private static class FakeClock implements LongSupplier {
        long now;
        public long getAsLong() { return now; }
        void advanceMs(long millis) { now += TimeUnit.MILLISECONDS.toNanos(millis); }
    }

    private static class RecordingDrive extends DriveSubsystem {
        double power;
        RecordingDrive() { super(new TeleOpController(0, 1)); }
        @Override public double[] driveRaw(double forward, double strafe, double turn) {
            power = forward;
            return new double[4];
        }
        @Override public void stop() { power = 0; }
    }
}
