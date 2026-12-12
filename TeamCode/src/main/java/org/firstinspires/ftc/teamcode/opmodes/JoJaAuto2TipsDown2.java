package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RoboConstants;

/**
 * From AutoPath/2tips-DOWN2.pp.json (RED numbers; BLUE is flipped automatically). 2026-11-20, updated 2026-12-10.
 * Same as 2tips-DOWN, plus a 2nd flower (match loader stop right after Shoot3) and Shoot4.
 *
 * Made faster to fit in 30 s (the step timer on the Driver Hub shows where the time goes):
 *   1) intake stops are AUTO2_INTAKE_WAIT_S (2 s) instead of 3 s
 *   3) the match loader goes DOWN while driving Flower1, so Matchloader-Down doesn't stop to wait for it
 *   5) auto shoot "empty" wait is AUTO2_SHOOT_EMPTY_S (0.6 s), and the flywheel keeps spinning from Shoot3 to Shoot4
 */
@Autonomous(name="JoJa 2tips-DOWN2", group="Pedro")
public class JoJaAuto2TipsDown2 extends JoJaPedroAuto {
    @Override
    protected Pose startPose() {
        return pose(55.08, 8.28, 90);
    }

    @Override
    protected void buildSteps() {
        intakeWaitS = RoboConstants.AUTO2_INTAKE_WAIT_S;
        shootEmptyS = RoboConstants.AUTO2_SHOOT_EMPTY_S;

        path("Shoot1", Then.SHOOT, constant(90),
                pt(57.87, 16.07));

        // Garden (bottom-left): no match loader. Drive in, intake + indexer, drive out
        path("Garden", Then.NOTHING, constant(90),
                pt(10.14, 18.40));
        path("Garden intake", Then.INTAKE_AFTER, constant(90),
                pt(9.21, 8.80));
        path("Garden end", Then.NOTHING, constant(90),
                pt(17.81, 16.59));
        path("Shoot2", Then.SHOOT, constant(90),
                pt(57.17, 16.32));

        // Flower 1 (left): match loader goes down near the end of Flower1
        path("Flower1", Then.APPROACH_LOADER, linear(90, 0),
                pt(34.58, 46.44), pt(23.84, 47.07));
        path("Matchloader-Down", Then.LOADER_DOWN, constant(0),
                pt(16.05, 46.92));
        path("Matchloader-up", Then.LOADER_UP, constant(0),
                pt(22.45, 47.15));
        // 2026-11-20 18:15 visualizer: Shoot3 now ends right next to flower 2 (Flower2 path removed).
        // Flywheel stays on after this shot: Shoot4 is soon, so it needs no spin-up
        path("Shoot3", Then.SHOOT_KEEP_SPINNING, linear(0, 294),
                pt(34.48, 46.20), pt(15.26, 118.90), pt(56.55, 98.90), pt(40.91, 123.57));

        // Flower 2 (top). No path before it to lower the match loader on, so this one waits for the servo (0.6 s)
        path("Matchloader-Down2", Then.LOADER_DOWN, constant(270),
                pt(44.71, 109.05), pt(49.43, 127.35));
        path("Matchloader-Up 2", Then.LOADER_UP, constant(270),
                pt(40.79, 122.90));
        path("Shoot4", Then.SHOOT, constant(270),
                pt(58.75, 116.43), pt(58.96, 124.96));

        path("Park", Then.PARK, tangent(),
                pt(61.14, 108.68), pt(30.10, 91.24), pt(11.63, 94.02));
    }
}
