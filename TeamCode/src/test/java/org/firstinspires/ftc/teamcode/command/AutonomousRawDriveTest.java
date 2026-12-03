package org.firstinspires.ftc.teamcode.command;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.control.TeleOpController;
import org.firstinspires.ftc.teamcode.sensor.Encoder;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.junit.Test;

/** Ensures autonomous commands bypass the driver-input processing path. */
public class AutonomousRawDriveTest {
    private static final double EPSILON = 1e-9;

    @Test
    public void gamepadRightStickIsConvertedFromClockwiseToCounterClockwise() {
        CapturingController controller = new CapturingController();
        controller.setSlewEnabled(false);
        Gamepad gamepad = new Gamepad();
        gamepad.right_stick_x = 0.5f;
        DefaultDriveCommand command = new DefaultDriveCommand(
                new DriveSubsystem(controller), gamepad);

        command.execute();

        assertEquals(1, controller.teleOpCalls);
        assertTrue("right-stick input must become a clockwise (negative) command",
                controller.turn < 0.0);
    }

    @Test
    public void timedMoveUsesRawDriveAndMapsNinetyDegreesToRight() {
        CapturingController controller = new CapturingController();
        MoveSpeedTimeCommand command = new MoveSpeedTimeCommand(
                new DriveSubsystem(controller), 0.5, 1.0, 90.0, 0.0);

        command.initialize();
        command.execute();

        assertEquals(0, controller.teleOpCalls);
        assertEquals(1, controller.rawCalls);
        assertEquals(0.0, controller.forward, EPSILON);
        assertEquals(0.5, controller.strafe, EPSILON);
    }

    @Test
    public void distanceMoveUsesRawPidOutput() {
        CapturingController controller = new CapturingController();
        Encoder encoder = new Encoder(() -> 0, 1.0);
        MoveDistanceCommand command = new MoveDistanceCommand(
                new DriveSubsystem(controller), encoder, 1.0, 0.0, 0.0, 0);

        command.initialize();
        command.execute();

        assertEquals(0, controller.teleOpCalls);
        assertEquals(1, controller.rawCalls);
        assertTrue(controller.forward > 0.0);
        assertEquals(0.0, controller.strafe, EPSILON);
    }

    @Test
    public void poseMoveUsesRightPositiveFieldTransform() {
        CapturingController controller = new CapturingController();
        Odometry odometry = zeroOdometry();
        odometry.setPosition(0.0, 0.0, Math.toRadians(90.0));
        MoveToPositionCommand command = new MoveToPositionCommand(
                new DriveSubsystem(controller), odometry, 10.0, 0.0, 90.0, 0);

        command.initialize();
        command.execute();

        assertEquals(0, controller.teleOpCalls);
        assertEquals(1, controller.rawCalls);
        assertEquals(0.0, controller.forward, EPSILON);
        assertTrue("field forward should be robot-right at +90 degrees", controller.strafe > 0.0);
    }

    @Test
    public void positiveHeadingErrorCommandsCounterClockwiseTurn() {
        CapturingController controller = new CapturingController();
        Odometry odometry = zeroOdometry();
        odometry.setPosition(0.0, 0.0, Math.toRadians(170.0));
        MoveToPositionCommand command = new MoveToPositionCommand(
                new DriveSubsystem(controller), odometry, 0.0, 0.0, -170.0, 0);

        command.initialize();
        command.execute();

        assertTrue("shortest heading error is +20 degrees (CCW)", controller.turn > 0.0);
    }

    @Test
    public void keepHeadingCorrectsDriftAndRecapturesHeadingOnReuse() {
        CapturingController controller = new CapturingController();
        Odometry odometry = zeroOdometry();
        odometry.setPosition(0.0, 0.0, Math.toRadians(170.0));
        MoveToPositionCommand command = new MoveToPositionCommand(
                new DriveSubsystem(controller), odometry, 10.0, 0.0, -999.0, 0);
        command.initialize();
        odometry.setPosition(0.0, 0.0, Math.toRadians(-170.0));
        command.execute();
        assertTrue("hold initial +170 heading across wraparound", controller.turn < 0.0);
        command.end(true);

        odometry.setPosition(0.0, 0.0, Math.toRadians(30.0));
        command.initialize();
        command.execute();
        assertEquals(0.0, controller.turn, EPSILON);
        odometry.setPosition(0.0, 0.0, Math.toRadians(20.0));
        command.execute();
        assertTrue("reuse must hold the new initial heading", controller.turn > 0.0);
    }

    private static Odometry zeroOdometry() {
        return new Odometry(
                new Encoder(() -> 0, 1.0),
                new Encoder(() -> 0, 1.0),
                () -> 0.0);
    }

    private static final class CapturingController extends TeleOpController {
        int teleOpCalls;
        int rawCalls;
        double forward;
        double strafe;
        double turn;

        CapturingController() {
            // Deliberately aggressive shaping: any accidental use is easy to detect.
            super(0.25, 3.0);
        }

        @Override
        public double[] update(double forward, double strafe, double turn) {
            teleOpCalls++;
            return super.update(forward, strafe, turn);
        }

        @Override
        public double[] updateRaw(double forward, double strafe, double turn) {
            rawCalls++;
            this.forward = forward;
            this.strafe = strafe;
            this.turn = turn;
            return super.updateRaw(forward, strafe, turn);
        }
    }
}
