package org.firstinspires.ftc.teamcode.pedro.procedures;

/** Run with run_pinpoint_tests.py; no FTC hardware required. */
public final class PinpointHalfTurnRegression {
    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }

    private static void fails(Runnable action, String message) {
        try {
            action.run();
        } catch (IllegalStateException expected) {
            return;
        }
        throw new AssertionError(message);
    }

    public static void main(String[] args) {
        PinpointHalfTurn turn = new PinpointHalfTurn(0, 0);
        check(turn.update(0, 0) == 0.30, "Start counterclockwise with bounded power");
        turn.update(3.0, 1);
        check(turn.update(-3.10, 1.1) < 0, "Wraparound overshoot must correct clockwise");
        check(turn.update(Math.PI, 1.2) == 0, "Brake at target");
        check(!turn.isComplete(), "Do not accept the first target crossing");
        turn.update(Math.PI - 0.04, 1.4);
        check(!turn.isComplete(), "Drift resets settling");
        turn.update(Math.PI, 1.5);
        turn.update(Math.PI, 1.81);
        check(turn.isComplete(), "Accept a settled half-turn across heading wrap");

        PinpointHalfTurn clockwise = new PinpointHalfTurn(0, 0);
        fails(() -> clockwise.update(-Math.PI / 2, 1), "Abort reversed heading feedback");
        fails(() -> new PinpointHalfTurn(0, 0).update(0, 15), "Stalled turn must time out");
        fails(() -> new PinpointHalfTurn(Double.NaN, 0), "Reject invalid initial heading");
        fails(() -> new PinpointHalfTurn(0, 0).update(Double.POSITIVE_INFINITY, 1),
                "Reject invalid heading feedback");

        // Exercise a simple inertial plant, including overshoot and braking, at 100 Hz.
        PinpointHalfTurn simulated = new PinpointHalfTurn(0, 0);
        double heading = 0;
        double velocity = 0;
        for (int i = 0; i < 1490 && !simulated.isComplete(); i++) {
            double power = simulated.update(Math.atan2(Math.sin(heading), Math.cos(heading)), i * 0.01);
            velocity += (power * 5 - velocity) * 0.2;
            heading += velocity * 0.01;
        }
        check(simulated.isComplete(), "Simulated turn must finish before timeout");
        check(Math.abs(heading - Math.PI) <= Math.toRadians(1), "Finish within one degree of 180");
        System.out.println("Pinpoint half-turn regressions passed");
    }
}
