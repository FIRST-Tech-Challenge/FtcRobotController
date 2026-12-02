package org.firstinspires.ftc.teamcode.pedro.procedures;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** BetaBot's real counts from Nov 27 2026 (tuner log), run through the 3-step math. */
public class ThreeWheel3MathTest {
    // Out backward 48 in (picker = Backward), then back forward to the mark.
    private static final long[] FWD_OUT = {24317, 24354, 224};
    private static final long[] FWD_BACK = {-24664, -24667, -81};
    // Out left 48 in, then back.
    private static final long[] STR_OUT = {-209, -522, 24501};
    private static final long[] STR_BACK = {200, 510, -24480};
    // One counterclockwise turn (log 9:28 PM run had L+9024 R-8930 S-22007 at 4:04 PM robot time).
    private static final long[] TURN = {9024, -8930, -22007};
    // Tape from Constants.LOCALIZER_CONFIG_BETA (cm converted): 6.92, -7.59, -18.25 cm.
    private static final double TL = 6.92 / 2.54, TR = -7.59 / 2.54, TS = -18.25 / 2.54;

    @Test public void forwardAveragesBothLegsAndBothPods() {
        ThreeWheel3Math.Push f = ThreeWheel3Math.forward(new ThreeWheel3Math.Legs(FWD_OUT, FWD_BACK), 48, -1);
        assertEquals(510.22, f.leftTicksPerInch, 0.01);
        assertEquals(510.64, f.rightTicksPerInch, 0.01);
        assertEquals(-1, f.leftDirection, 0);   // REVERSE, as in Constants
        assertEquals(-1, f.rightDirection, 0);  // REVERSE
        assertTrue(Math.abs(f.leftReturnInches) < 1.0);
    }

    @Test public void strafeDirectionAndScale() {
        ThreeWheel3Math.Push f = ThreeWheel3Math.forward(new ThreeWheel3Math.Legs(FWD_OUT, FWD_BACK), 48, -1);
        ThreeWheel3Math.Push s = ThreeWheel3Math.strafe(new ThreeWheel3Math.Legs(STR_OUT, STR_BACK), 48, 1, f);
        assertEquals(1, s.strafeDirection, 0);  // FORWARD, as in Constants
        assertEquals(510.2, s.strafeTicksPerInch, 0.2);
    }

    @Test public void turnGivesSpacingNearTapeAndCenterFromTape() {
        ThreeWheel3Math.Push f = ThreeWheel3Math.forward(new ThreeWheel3Math.Legs(FWD_OUT, FWD_BACK), 48, -1);
        ThreeWheel3Math.Push s = ThreeWheel3Math.strafe(new ThreeWheel3Math.Legs(STR_OUT, STR_BACK), 48, 1, f);
        ThreeWheel3Math.Turn t = ThreeWheel3Math.turn(TURN, 1, f, s, TL, TR, TS);
        assertEquals(5.60, t.spacingSpin, 0.02);                       // tape says 5.71
        assertEquals((TL + TR) / 2, (t.leftPodY + t.rightPodY) / 2, 1e-9); // center from tape
        assertEquals(t.spacingSpin, t.leftPodY - t.rightPodY, 1e-9);     // spacing from the spin
        assertTrue(t.leftPodY > 0 && t.rightPodY < 0);
        assertEquals(-6.86, t.strafePodXSpin, 0.05);                    // tape says -7.19
        assertEquals(TS, t.strafePodX, 1e-9);
        assertTrue(Math.abs(t.headingWithTapeDegrees - 360) < 36);     // the turn count check passes
    }

    @Test public void roundTripsBetweenLinesGiveScaleAndDirections() {
        // 3 round trips between lines 96 in apart, first leg backward (picker Backward); BetaBot counts go up backward
        java.util.List<long[]> legs = new java.util.ArrayList<>();
        double tpi = 504.2;
        double[] hit = {96.05, -95.96, 96.03, -96.02, 95.97, -96.06};   // clicking within 1/16 in of each line
        for (double d : hit) legs.add(new long[]{Math.round(d * tpi), Math.round(d * tpi * 1.0005), Math.round(d * 2)});
        ThreeWheel3Math.Push f = ThreeWheel3Math.forwardMarks(legs, 96, -1);
        assertEquals(tpi, (f.leftTicksPerInch + f.rightTicksPerInch) / 2, 0.4);
        assertEquals(-1, f.leftDirection, 0);
        assertEquals(-1, f.rightDirection, 0);
        java.util.List<long[]> side = new java.util.ArrayList<>();
        for (double d : hit) side.add(new long[]{Math.round(d * 3), Math.round(-d * 2), Math.round(-d * 507.1)});
        ThreeWheel3Math.Push s = ThreeWheel3Math.strafeMarks(side, 96, 1, f);   // first leg left, strafe counts down going left
        assertEquals(507.1, s.strafeTicksPerInch, 0.4);
        assertEquals(-1, s.strafeDirection, 0);
    }
}
