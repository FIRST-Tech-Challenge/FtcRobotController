package org.firstinspires.ftc.teamcode.pedro.procedures;

/** Heading-only control: offset tuning must not use uncalibrated X/Y feedback. */
final class PinpointHalfTurn {
    private final double startedAt;
    private double lastHeading;
    private double rotation;
    private double settledAt = Double.NaN;
    private boolean complete;

    PinpointHalfTurn(double heading, double now) {
        if (!Double.isFinite(heading)) {
            throw new IllegalStateException("Pinpoint heading is not finite");
        }
        lastHeading = heading;
        startedAt = now;
    }

    double update(double heading, double now) {
        if (!Double.isFinite(heading)) {
            throw new IllegalStateException("Pinpoint heading is not finite");
        }
        if (now - startedAt >= 15.0) {
            throw new IllegalStateException("Pinpoint 180 degree turn timed out; check heading and drivetrain directions");
        }
        // Accumulate signed travel across the +/- pi boundary without choosing a clockwise half-turn.
        double delta = heading - lastHeading;
        rotation += Math.atan2(Math.sin(delta), Math.cos(delta));
        lastHeading = heading;
        if (rotation < -Math.toRadians(10)) {
            throw new IllegalStateException("Pinpoint heading decreased during a CCW turn; check mounting and motor directions");
        }
        double error = Math.PI - rotation;
        if (Math.abs(error) <= Math.toRadians(1.0)) {
            if (Double.isNaN(settledAt)) settledAt = now;
            complete = now - settledAt >= 0.3;
            return 0.0;
        }
        settledAt = Double.NaN;
        complete = false;
        return Math.copySign(Math.min(0.30, Math.max(0.10, Math.abs(error) * 0.8)), error);
    }

    boolean isComplete() {
        return complete;
    }
}
