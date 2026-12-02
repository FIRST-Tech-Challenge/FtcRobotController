package org.firstinspires.ftc.teamcode.pedro.procedures;

import java.util.EnumMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/** One measurement set on this Control Hub, scoped to the active hardware configuration. */
final class ThreeWheelCapture {
    enum Step {
        SETUP("Setup"), LEFT("Left pod"), RIGHT("Right pod"), STRAFE("Strafe"),
        LEFT_OFFSET("Left offset"), RIGHT_OFFSET("Right offset"), TURN("Turn multiplier");

        final String label;

        Step(String label) { this.label = label; }

        boolean isPush() { return this == LEFT || this == RIGHT || this == STRAFE; }

        String blockedBy(ThreeWheelCapture capture) {
            if (this == SETUP) return "";
            if (capture == null) return "Complete Setup first";
            if (isPush()) return "";
            if (!capture.valid(LEFT) || !capture.valid(RIGHT) || !capture.valid(STRAFE)) {
                return "Needs all three pushes";
            }
            if (this == TURN && (!capture.valid(LEFT_OFFSET) || !capture.valid(RIGHT_OFFSET))) {
                return "Needs both offsets";
            }
            return "";
        }
    }

    static final class Reading {
        final String summary;
        final ResolutionMeasurement push;
        final List<Double> offset;
        final Double multiplier;
        boolean stale;

        Reading(String summary, ResolutionMeasurement push, List<Double> offset, Double multiplier) {
            this.summary = summary;
            this.push = push;
            this.offset = offset;
            this.multiplier = multiplier;
        }
    }

    final String profile;
    final List<String> ports;
    final double distance;
    final double podSeparation;
    final double strafePodDistance;
    final long createdAt = System.currentTimeMillis();
    final String build;
    final Map<Step, Reading> readings = new EnumMap<>(Step.class);
    Step selected = Step.LEFT;
    long updatedAt = createdAt;
    boolean complete;

    ThreeWheelCapture(String profile, List<String> ports, double distance,
                      double podSeparation, double strafePodDistance, String build) {
        this.profile = profile;
        this.ports = List.copyOf(ports);
        this.distance = distance;
        this.podSeparation = podSeparation;
        this.strafePodDistance = strafePodDistance;
        this.build = build;
    }

    boolean valid(Step step) {
        Reading reading = readings.get(step);
        return reading != null && !reading.stale;
    }

    Step next() {
        for (Step step : Step.values()) {
            if (step != Step.SETUP && !valid(step)) return step;
        }
        return Step.TURN;
    }

    void accept(Step step, Reading reading) {
        readings.put(step, reading);
        if (step.isPush()) {
            markStale(Step.LEFT_OFFSET);
            markStale(Step.RIGHT_OFFSET);
        }
        if (step != Step.TURN) markStale(Step.TURN);
        complete = false;
        updatedAt = System.currentTimeMillis();
        selected = next();
    }

    private void markStale(Step step) {
        Reading reading = readings.get(step);
        if (reading != null) reading.stale = true;
    }

    static String describePush(ResolutionMeasurement reading, double distance) {
        return String.format(Locale.ROOT, "%+,.0f ticks / %.2f in · %.2f ticks/in",
                reading.primaryTicks, distance, reading.ticksPerInch);
    }

    static String describeOffset(List<Double> offset) {
        return String.format(Locale.ROOT, "%+.2f in pod offset · %+.2f in strafe travel",
                offset.get(0), offset.get(1) * Math.PI);
    }
}
