package org.firstinspires.ftc.teamcode.pedro.procedures;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/** A simulated robot with known geometry drives the refine loops by hand (off-center pivots, rough lengths). */
public class ThreeWheelRefineTest {
    static final double TPI = 504.2, LY = 2.724, RY = -2.988, SX = -7.185;
    static final double[] DIRS = {1, 1, 1};

    /** Pod counts recorder for a robot moving in its own frame. */
    static final class Sim {
        double l, r, s;
        final List<long[]> samples = new ArrayList<>();
        Sim() { samples.add(new long[]{0, 0, 0}); }
        /** Move by robot-frame (dx, dy) inches and turn dTh radians about robot-frame pivot (px, py), in small steps. */
        Sim move(double dx, double dy, double dTh, double px, double py) {
            int n = 400;
            for (int i = 0; i < n; i++) {
                double w = dTh / n, vx = dx / n + w * py, vy = dy / n - w * px;
                l += (vx - w * LY) * TPI;
                r += (vx - w * RY) * TPI;
                s += (vy + w * SX) * TPI;
                samples.add(new long[]{Math.round(l), Math.round(r), Math.round(s)});
            }
            return this;
        }
    }

    static List<long[]> loop1(int rounds, double px, double py) {
        Sim sim = new Sim();
        for (int i = 0; i < rounds; i++) {
            sim.move(47.3, 0, 0, 0, 0).move(0, 0, Math.PI, px, py);
            // after a turn about an off-center pivot the robot isn't where it started the turn; walk the return
            // leg so it ends on the start mark: replay the true geometry to see where it is, then go there.
            double[] at = ThreeWheelRefine.replay(sim.samples, DIRS, truth());
            double c = Math.cos(at[2]), s = Math.sin(at[2]);
            sim.move(-(at[0] * c + at[1] * s), -(-at[0] * s + at[1] * c), 0, 0, 0);   // straight back to the mark
            sim.move(0, 0, Math.PI, -px, -py);
            at = ThreeWheelRefine.replay(sim.samples, DIRS, truth());
            c = Math.cos(at[2]); s = Math.sin(at[2]);
            sim.move(-(at[0] * c + at[1] * s), -(-at[0] * s + at[1] * c), 0, 0, 0);   // nudge onto the mark
        }
        return sim.samples;
    }

    static List<long[]> loop3(double px, double py) {
        Sim sim = new Sim();
        sim.move(48.6, 0, 0, 0, 0).move(0, 0, Math.PI / 2, px, py);
        double[] at = ThreeWheelRefine.replay(sim.samples, DIRS, truth());
        double c = Math.cos(at[2]), s = Math.sin(at[2]);
        sim.move(-(at[0] * c + at[1] * s), -(-at[0] * s + at[1] * c), 0, 0, 0);       // strafe back to the mark
        sim.move(0, 0, -Math.PI / 2, -px, py);
        at = ThreeWheelRefine.replay(sim.samples, DIRS, truth());
        c = Math.cos(at[2]); s = Math.sin(at[2]);
        sim.move(-(at[0] * c + at[1] * s), -(-at[0] * s + at[1] * c), 0, 0, 0);
        return sim.samples;
    }

    static ThreeWheelRefine.Params truth() { return new ThreeWheelRefine.Params(1 / TPI, 1 / TPI, LY, RY, SX); }

    @Test public void truthClosesEveryLoop() {
        for (List<long[]> loop : Arrays.asList(loop1(2, 0.4, -0.3), loop3(-0.3, 0.2))) {
            double[] e = ThreeWheelRefine.closure(loop, DIRS, truth());
            assertTrue(Math.hypot(e[0], e[1]) < 0.05, "closes within 0.05 in: " + Arrays.toString(e));
        }
    }

    @Test public void recoversSpacingAndStrafeRatioFromWrongStartingSettings() {
        List<List<long[]>> loops = Arrays.asList(loop1(2, 0.4, -0.3), loop1(3, -0.2, 0.5), loop3(-0.3, 0.2));
        List<String> names = Arrays.asList("Loop 1 (2 rounds)", "Loop 1 (3 rounds)", "Loop 3");
        // a wrong existing calibration: spacing 5.40 instead of 5.712, strafe scale 3% off; tape is right
        double center = (LY + RY) / 2;
        ThreeWheelRefine.Params start = new ThreeWheelRefine.Params(1 / TPI, 1.03 / TPI, center + 2.70, center - 2.70, SX);
        ThreeWheelRefine.Result r = ThreeWheelRefine.solve(loops, names, DIRS, start, LY, RY, SX);
        assertEquals(LY - RY, r.refined.leftPodY - r.refined.rightPodY, 0.01);
        assertEquals(1.0, r.refined.strafeInPerTick / r.refined.forwardInPerTick, 0.002);
        for (String line : r.lines) System.out.println(line);
    }

    @Test public void podPositionsAreInvisibleToClosedLoops() {
        // shifting the pod center or the strafe pod doesn't change where a closed loop ends: that's why they come from tape
        List<long[]> loop = loop1(2, 0.4, -0.3);
        double[] a = ThreeWheelRefine.closure(loop, DIRS, truth());
        double[] b = ThreeWheelRefine.closure(loop, DIRS, new ThreeWheelRefine.Params(1 / TPI, 1 / TPI, LY + 0.5, RY + 0.5, SX + 0.7));
        assertEquals(a[0], b[0], 0.02);
        assertEquals(a[1], b[1], 0.02);
    }

    @Test public void legsGiveAbsoluteScale() {
        List<long[]> legs = new ArrayList<>();
        for (int i = 0; i < 6; i++) {
            double sign = i % 2 == 0 ? 1 : -1, twist = 0.01 * (i % 3);   // a little twist each leg
            double d = 96.0 + (i % 2 == 0 ? 0.05 : -0.04);               // clicking within 1/16 in of the mark
            legs.add(new long[]{Math.round(sign * (d - twist * LY) * TPI), Math.round(sign * (d - twist * RY) * TPI), 0});
        }
        assertEquals(TPI, ThreeWheelRefine.ticksPerInchFromLegs(legs, DIRS, 96.0), 0.3);
    }
}
