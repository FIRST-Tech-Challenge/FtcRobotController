package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.ThreeWheelLocalizer;
import com.pedropathing.tuning.autotune.Tuner;
import com.pedropathing.tuning.autotune.Procedure;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;
import org.firstinspires.ftc.teamcode.pedro.procedures.ThreeWheelHistory;
import org.firstinspires.ftc.teamcode.pedro.procedures.ThreeWheel3Tuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.ThreeWheelLive;
import org.firstinspires.ftc.teamcode.pedro.procedures.ThreeWheelTuner;

public class Tuning {
    static {
        // Live numbers during measurements and "Take over" for a stale page connection (port 10159).
        ThreeWheelLive.start();
    }

    @Tuner(name = "Three Wheel Tuner (3 steps)")
    public static Procedure threeWheel3() {
        ThreeWheelLive.start();
        return new ThreeWheel3Tuner();
    }

    @Tuner(name = "Three Wheel Tuner")
    public static Procedure threeWheelTuner() {
        return new ThreeWheelTuner();
    }

    @Tuner(name = "Past measurements")
    public static Procedure pastMeasurements() {
        return new ThreeWheelHistory();
    }

    @Tuner(name = "Mecanum Tuner")
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    @Tuner(name = "Foresight Tuner")
    public static Procedure foresightTuner() {
        return new ForesightTuner((hardwareMap) -> new ThreeWheelLocalizer(hardwareMap, Constants.localizerConfigFor(hardwareMap)), (hardwareMap) -> new Mecanum(hardwareMap, Constants.DRIVETRAIN_CONFIG));
    }

    @Tuner(name = "Follower Tests")
    public static Procedure tests() {
        return new Tests(hardwareMap -> new Mecanum(hardwareMap, Constants.DRIVETRAIN_CONFIG), (hardwareMap -> new ThreeWheelLocalizer(hardwareMap, Constants.localizerConfigFor(hardwareMap))), null /*  () -> new Foresight(Constants.FORESIGHT_CONFIG) */);
    }
}
