package org.firstinspires.ftc.teamcode.methods;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

public final class AutoPaths {
    private AutoPaths() {}
    private static final PoseFactory poseFactory = PoseFactory.degrees();

    public static final class GeneralPoints {
        private GeneralPoints() {}

        // close (bottom) side
        public static final Pose startClose =
                poseFactory.of(56, 8, 90);

        public static final Pose shootClose =
                poseFactory.of(56, 12, 90);

        public static final Pose aimAssist = poseFactory.of(11.34150467519685, 13.251726045383244, 86.75819664890419);

        public static final Pose flowerWaitClose =
                poseFactory.of(33, 46.5, 180);

        public static final Pose flowerClose =
                poseFactory.of(12, 48.5, 180);

        public static final Pose jiggleC =
                poseFactory.of(11.7, 48.5, 170);

        public static final Pose cornerCollect =
                poseFactory.of(9.5, 8.0, 180);

        public static final Pose parkCorner =
                poseFactory.of(12, 10, 180);

        public static final Pose parkUp =
                poseFactory.of(15, 94, 270);

        // far (top) side
        public static final Pose startFar =
                poseFactory.of(61.43, 133.35, 270);

        public static final Pose shootFar =
                poseFactory.of(57, 130, 270);

        public static final Pose farFlowerVia =
                poseFactory.of(58.387975978100386, 128.35222355399546, 271.8550682226753);

        public static final Pose flowerWaitFar =
                poseFactory.of(47, 117, 80);

        public static final Pose flowerFar =
                poseFactory.of(47, 126.5, 90);
//feet <3
        public static final Pose jiggle =
                poseFactory.of(47, 126.25, 90);

        public static final Pose midBack =
                poseFactory.of(47, 125, 90);

        public static final Pose parkFar =
                poseFactory.of(15, 116, 90);
    }

    // GENERAL PATHS (shared by more than one auto)
    public static final class GeneralPaths {

        private GeneralPaths() {}

        // start -> close shooting spot (first move of every close auto)
        public static Path startToShootClose() {
            return Paths.line(GeneralPoints.startClose, GeneralPoints.shootClose)
                    .linear(GeneralPoints.startClose, GeneralPoints.shootClose);
        }

        // close shooting spot -> close flower wait spot
        public static Path shootCloseToFlowerWait() {
            return Paths.line(GeneralPoints.shootClose, GeneralPoints.flowerWaitClose)
                    .linear(GeneralPoints.shootClose, GeneralPoints.flowerWaitClose);
        }

        public static Path flowerCloseTo() {
            return Paths.line(GeneralPoints.flowerWaitClose, GeneralPoints.flowerClose)
                    .linear(GeneralPoints.flowerWaitClose, GeneralPoints.flowerClose);
        }

        public static Path flowerCloseFro() {
            return Paths.line(GeneralPoints.flowerClose, GeneralPoints.flowerWaitClose)
                    .linear(GeneralPoints.flowerClose, GeneralPoints.flowerWaitClose);
        }

        public static Path flowerFarTo() {
            return Paths.line(GeneralPoints.flowerWaitFar, GeneralPoints.flowerFar)
                    .linear(GeneralPoints.flowerWaitFar, GeneralPoints.flowerFar);
        }

        public static Path flowerFarFro() {
            return Paths.line(GeneralPoints.flowerFar, GeneralPoints.flowerWaitFar)
                    .linear(GeneralPoints.flowerFar, GeneralPoints.flowerWaitFar);
        }

        public static Path flowerJiggle() {
            return Paths.line(GeneralPoints.flowerFar, GeneralPoints.jiggle)
                    .linear(GeneralPoints.flowerFar, GeneralPoints.jiggle);
        }

        public static Path jiggleFlower() {
            return Paths.line(GeneralPoints.jiggle, GeneralPoints.flowerFar)
                    .linear(GeneralPoints.jiggle, GeneralPoints.flowerFar);
        }

        public static Path halfJiggle() {
            return Paths.line(GeneralPoints.flowerFar, GeneralPoints.midBack)
                    .linear(GeneralPoints.flowerFar, GeneralPoints.midBack);
        }

        public static Path lilShoot() {
            return Paths.line(GeneralPoints.cornerCollect, GeneralPoints.aimAssist);
        }

        public static Path flowerJiggleC() {
            return Paths.line(GeneralPoints.flowerClose, GeneralPoints.jiggleC)
                    .linear(GeneralPoints.flowerClose, GeneralPoints.jiggleC);
        }

        public static Path jiggleFlowerC() {
            return Paths.line(GeneralPoints.jiggleC, GeneralPoints.flowerClose)
                    .linear(GeneralPoints.jiggleC, GeneralPoints.flowerClose);
        }
    }

    // TIP (2Tip)
    public static final class Tip {

        private Tip() {}

        // ---------- POSES ----------

        // corner -> far shoot curve: runs up the x~32 lane, left of the hive
        public static final Pose farControl1 =
                poseFactory.of(51, 28, 0);

        public static final Pose farControl2 =
                poseFactory.of(36, 63, 0);

        public static final Pose farControl3 =
                poseFactory.of(6, 90, 0);

        public static final Pose farControl4 =
                poseFactory.of(49, 112, 0);

        public static final Pose shootThingy =
                poseFactory.of(58.387975978100386, 128.35222355399546, 271.8550682226753);

        public static final Pose parkControl =
                poseFactory.of(5, 135, 0);

        // ---------- PATHS ----------

        // shoot spot -> corner in one move (was path2wall + path21).
        // Same straight lane along the wall; the 90->180 turn is done by 55%,
        // which is where the old (30, 11) stop was.
        public static Path shootCloseToCorner() {
            return Paths.line(GeneralPoints.shootClose, GeneralPoints.cornerCollect)
                    .linear(GeneralPoints.shootClose, GeneralPoints.cornerCollect, 0.55);
        }

        // corner -> far shoot spot in one move (was path22 + path3).
        // Holds 180 until the robot is ~30" off both walls, then turns to 270.
        public static Path cornerToFarShoot() {
            return Paths.curve(
                    GeneralPoints.aimAssist,
                    farControl1,
                    farControl2,
                    farControl3,
                    farControl4,
                    GeneralPoints.farFlowerVia
            ).heading(Interpolator.piecewise()
                    .until(0.2, Interpolator.constant(GeneralPoints.aimAssist))
                    .until(1.0, Interpolator.linear(GeneralPoints.aimAssist, GeneralPoints.farFlowerVia)));
        }

        // far shoot spot -> far flower wait (was path4, which had a hairpin)
        public static Path farShootToFlowerWait() {
            return Paths.line(GeneralPoints.farFlowerVia, GeneralPoints.flowerWaitFar)
                    .linear(GeneralPoints.farFlowerVia, GeneralPoints.flowerWaitFar);
        }

        // far flower wait -> park (was path5, unchanged)
        public static Path shootThingy() {
            return Paths.line(
                    GeneralPoints.flowerWaitFar,
                    //parkControl,
                    shootThingy
            ).linear(GeneralPoints.flowerWaitFar, shootThingy);
        }
    }

    /** Red2Tip alone uses the exact recorded shooting poses; shared auto routes stay unchanged. */
    public static final class Red2TipPoints {
        private Red2TipPoints() {}
        // close: Dec 11 waypoint 1 (3.6 in from the old close spot). corner: frozen pre-Dec-11 value (old ID 2).
        // far: Dec 11 far-side waypoint (row 6 of the far CSV), 7.3 in from the old far spot.
        public static final ShootingWaypoints.Point close = ShootingWaypoints.CLOSE.get(0); // ID 1
        public static final ShootingWaypoints.Point corner = ShootingWaypoints.RED2TIP_CORNER;
        public static final ShootingWaypoints.Point far = ShootingWaypoints.RED2TIP_FAR;
        public static final Pose startClose = recordedPose(close);
        public static final Pose aimAssist = recordedPose(corner);
        public static final Pose farShoot = recordedPose(far);

        private static Pose recordedPose(ShootingWaypoints.Point point) {
            return poseFactory.of(point.x, point.y, point.headingDeg);
        }
    }

    /**
     * Red2Tip: the old (pre-optimization) route shapes, ending each shooting leg on
     * its recorded waypoint so the recorded turret angle / flywheel speed are valid.
     */
    public static final class Red2TipPaths {
        private Red2TipPaths() {}

        // ---------- POSES ----------

        public static final Pose cornerWait =
                poseFactory.of(30, 11, 180);

        // Close shooting stop: the exact pose where waypoint 1's turret angle and speed were recorded.
        // Was the old ID 1 pose (58.22274275652067, 11.869801198403668, 90.19369300896139).
        public static final Pose coolio = Red2TipPoints.startClose;

        // old path3 controls (flower wait -> far shoot, up the left side of the hive)
        public static final Pose farControl1 =
                poseFactory.of(36, 12, 0);

        public static final Pose DUMYCONT =
                poseFactory.of(17, 23, 0);


        public static final Pose closeControl1 =
                poseFactory.of(30, 20, 0);

        public static final Pose farControl2 =
                poseFactory.of(21, 3, 0);

        public static final Pose farControl3 =
                poseFactory.of(37, 140, 0);

        public static final Pose farControl4=
                poseFactory.of(35, 113, 0);

        // old path4 control (far shoot -> far flower wait)
        public static final Pose flowerWaitControl =
                poseFactory.of(45, 113, 0);

        public static final Pose flowerFarControl =
                poseFactory.of(27, 100, 0);

        public static final Pose parkControl =
                poseFactory.of(34, 110, 0);



        // ---------- PATHS ----------

        // old path2wall (now starts at the start pose, where the first volley is recorded)
        public static Path startToCornerWait() {
            return Paths.curve(coolio, closeControl1, cornerWait)
                    .linear(coolio, cornerWait);
        }

        public static Path DUMMYPATH() {
            return Paths.curve(coolio, DUMYCONT, GeneralPoints.parkUp)
                    .linear(coolio, GeneralPoints.parkUp);
        }

        // old path21
        public static Path cornerWaitToCorner() {
            return Paths.line(cornerWait, GeneralPoints.cornerCollect)
                    .linear(cornerWait, GeneralPoints.cornerCollect);
        }

        public static Path thingthing() {
            return Paths.line(GeneralPoints.startClose, coolio).linear(GeneralPoints.startClose, coolio);
        }

        // corner -> recorded corner shooting spot
        public static Path lilShoot() {
            return Paths.line(GeneralPoints.cornerCollect, Red2TipPoints.aimAssist)
                    .linear(GeneralPoints.cornerCollect, Red2TipPoints.aimAssist);
        }

        // old path22 (now starts at the corner shooting spot)
        public static Path aimAssistToCornerWait() {
            return Paths.line(GeneralPoints.cornerCollect, cornerWait)
                    .linear(GeneralPoints.cornerCollect, cornerWait);
        }

        // old path3, ending on the recorded far shooting spot.
        // Starts at cornerWait (30, 11) because that is where the robot actually is
        // when Red2Tip / Red2TipJsPArk run this (right after aimAssistToCornerWait).
        public static Path flowerWaitToFarShoot() {
            return Paths.curve(
                    GeneralPoints.cornerCollect,
                    farControl1,
                    farControl2,
                    farControl3,
                    Red2TipPoints.farShoot
            ).linear(GeneralPoints.cornerCollect, Red2TipPoints.farShoot);
        }

        // old path4, starting from the recorded far shooting spot
        public static Path farShootToFlowerWait() {
            return Paths.curve(
                    Red2TipPoints.farShoot,
                    farControl4,
                    GeneralPoints.flowerWaitFar
            ).linear(Red2TipPoints.farShoot, GeneralPoints.flowerWaitFar);
        }

        public static Path farShootToParl() {
            return Paths.line(
                    Red2TipPoints.farShoot,
                    GeneralPoints.parkFar
            ).linear(Red2TipPoints.farShoot, GeneralPoints.parkFar);
        }


        // back to the far shooting spot for the last volley
        public static Path shootThingy() {
            return Paths.curve(GeneralPoints.flowerWaitFar, flowerFarControl, Red2TipPoints.farShoot)
                    .linear(GeneralPoints.flowerWaitFar, Red2TipPoints.farShoot);
        }

        public static Path park() {
            return Paths.curve(Red2TipPoints.farShoot, parkControl, GeneralPoints.parkFar)
                    .linear(Red2TipPoints.farShoot, GeneralPoints.parkFar);
        }

        public static Path parkUDF() {
            return Paths.curve(Red2TipPoints.farShoot, parkControl, GeneralPoints.parkUp)
                    .linear(Red2TipPoints.farShoot, GeneralPoints.parkUp);
        }



    }

    // CORNER (1Tip)
    public static final class Corner {

        private Corner() {}

        // starts at the recorded close shooting pose (waypoint 1), where Red1Tip now shoots
        public static Path park() {
            return Paths.line(Red2TipPoints.startClose, GeneralPoints.parkCorner)
                    .linear(Red2TipPoints.startClose, GeneralPoints.parkCorner);
        }
    }

    // FLOWER (1Tip + Flower)
    public static final class Flower {

        private Flower() {}

        public static Path park() {
            return Paths.line(GeneralPoints.flowerWaitClose, GeneralPoints.parkCorner)
                    .linear(GeneralPoints.flowerWaitClose, GeneralPoints.parkCorner);
        }
    }

    // 3Tip
    public static final class TweaTip {

        private TweaTip() {}

        // ---------- POSES ----------

        public static final Pose shoot =
                poseFactory.of(36, 12, 180);

        public static final Pose park =
                poseFactory.of(10, 90, 270);

        // ---------- PATHS ----------

        public static Path flowerWaitToShoot() {
            return Paths.line(GeneralPoints.flowerWaitClose, shoot)
                    .linear(GeneralPoints.flowerWaitClose, shoot);
        }

        public static Path WallTo() {
            return Paths.line(shoot, GeneralPoints.cornerCollect)
                    .linear(shoot, GeneralPoints.cornerCollect);
        }

        public static Path WallFro() {
            return Paths.line(GeneralPoints.cornerCollect, shoot)
                    .linear(GeneralPoints.cornerCollect, shoot);
        }

        public static Path park() {
            return Paths.line(shoot, park)
                    .linear(shoot, park);
        }
    }

    // CORNERUP (1Tip + Park)
    public static final class CornerUp {

        private CornerUp() {}

        public static final Pose parkControl =
                poseFactory.of(20, 37, 0);

        public static Path park() {
            return Paths.curve(
                    GeneralPoints.shootClose,
                    parkControl,
                    GeneralPoints.parkUp
            ).linear(GeneralPoints.shootClose, GeneralPoints.parkUp);
        }
    }

    // FLOWERUP (1Tip + Flower + Park)
    public static final class FlowerUp {

        private FlowerUp() {}

        public static Path park() {
            return Paths.line(GeneralPoints.flowerWaitClose, GeneralPoints.parkUp)
                    .linear(GeneralPoints.flowerWaitClose, GeneralPoints.parkUp);
        }
    }

    // OPP (1TipFar)
    public static final class Opp {

        private Opp() {}

        // ---------- POSES ----------

        public static final Pose collect =
                poseFactory.of(26, 126, 90);

        public static final Pose park =
                poseFactory.of(15, 113, 90);

        // ---------- PATHS ----------

        public static Path startToShoot() {
            return Paths.line(GeneralPoints.startFar, GeneralPoints.shootFar)
                    .linear(GeneralPoints.startFar, GeneralPoints.shootFar);
        }

        // far shoot spot -> far flower wait (was path3, which had a hairpin)
        public static Path shootToFlowerWait() {
            return Paths.line(GeneralPoints.shootFar, GeneralPoints.flowerWaitFar)
                    .linear(GeneralPoints.shootFar, GeneralPoints.flowerWaitFar);
        }

        public static Path flowerWaitToCollect() {
            return Paths.line(GeneralPoints.flowerWaitFar, collect)
                    .linear(GeneralPoints.flowerWaitFar, collect);
        }

        public static Path collectCreep() {
            return Paths.line(collect, GeneralPoints.parkFar)
                    .linear(collect, GeneralPoints.parkFar);
        }

        public static Path park() {
            return Paths.line(GeneralPoints.parkFar, park)
                    .linear(GeneralPoints.parkFar, park);
        }
    }
}
