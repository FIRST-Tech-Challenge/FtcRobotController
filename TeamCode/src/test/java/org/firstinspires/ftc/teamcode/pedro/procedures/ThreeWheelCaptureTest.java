package org.firstinspires.ftc.teamcode.pedro.procedures;

import org.junit.jupiter.api.Test;

import java.util.List;

import static org.firstinspires.ftc.teamcode.pedro.procedures.ThreeWheelCapture.Step.*;
import static org.junit.jupiter.api.Assertions.*;

class ThreeWheelCaptureTest {
    private final ThreeWheelCapture capture = new ThreeWheelCapture(
            "2026-plan-a", List.of("left", "right", "strafe", "lf", "lr", "rf", "rr"),
            48, 5.71, 7.19, "test-build");

    private final ThreeWheelCapture.Reading left = push(-24521);
    private final ThreeWheelCapture.Reading right = push(-24464);
    private final ThreeWheelCapture.Reading leftOffset =
            new ThreeWheelCapture.Reading("Left offset", null, List.of(2.7, -7.2), null);
    private final ThreeWheelCapture.Reading rightOffset =
            new ThreeWheelCapture.Reading("Right offset", null, List.of(-3.0, -7.2), null);
    private final ThreeWheelCapture.Reading turn =
            new ThreeWheelCapture.Reading("Turn", null, null, 0.00198);

    @Test
    void resumesAtInterruptedStrafeWithBothForwardReadings() {
        capture.accept(LEFT, left);
        capture.accept(RIGHT, right);
        capture.selected = STRAFE;

        String disk = ThreeWheelStore.JSON.toJson(List.of(capture));
        ThreeWheelCapture reopened = ThreeWheelStore.decode(disk).get(0);

        assertEquals(STRAFE, reopened.selected);
        assertEquals("test-build", reopened.build);
        assertEquals(-24521, reopened.readings.get(LEFT).push.primaryTicks);
        assertEquals(-24464, reopened.readings.get(RIGHT).push.primaryTicks);
        assertNull(reopened.readings.get(STRAFE));
        assertEquals("Needs all three pushes", LEFT_OFFSET.blockedBy(reopened));
    }

    @Test
    void replacingStrafeKeepsForwardReadingsAndMarksOldRotations() {
        capture.accept(LEFT, left);
        capture.accept(RIGHT, right);
        capture.accept(STRAFE, push(24576));
        capture.accept(LEFT_OFFSET, leftOffset);
        capture.accept(RIGHT_OFFSET, rightOffset);
        capture.accept(TURN, turn);

        capture.accept(STRAFE, push(24386));

        assertSame(left, capture.readings.get(LEFT));
        assertSame(right, capture.readings.get(RIGHT));
        assertSame(leftOffset, capture.readings.get(LEFT_OFFSET));
        assertTrue(leftOffset.stale);
        assertTrue(rightOffset.stale);
        assertTrue(turn.stale);
        assertEquals("", RIGHT_OFFSET.blockedBy(capture));
        assertEquals("Needs both offsets", TURN.blockedBy(capture));
    }

    @Test
    void oppositePushKeepsMagnitudeAndInferredDirectionButPreservesRawSign() {
        ResolutionMeasurement forward = ThreeWheelChecks.resolutionAtStop(48, -24521, 71, -24521, 71, -24521, 1);
        ResolutionMeasurement backward = ThreeWheelChecks.resolutionAtStop(48, 0, 0, 24521, -71, 24521, -1);

        assertNotNull(forward);
        assertNotNull(backward);
        assertEquals(forward.ticksPerInch, backward.ticksPerInch);
        assertEquals(forward.direction, backward.direction);
        assertEquals(-forward.primaryTicks, backward.primaryTicks);
    }

    private static ThreeWheelCapture.Reading push(double ticks) {
        ResolutionMeasurement reading = new ResolutionMeasurement(Math.abs(ticks / 48), Math.signum(ticks), ticks, 0);
        return new ThreeWheelCapture.Reading(ThreeWheelCapture.describePush(reading, 48), reading, null, null);
    }
}
