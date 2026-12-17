package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.localizers.OTOSConfig;
import com.pedropathing.revhub.localizers.OTOSLocalizer;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.List;

public class OTOSTuner extends Procedure {
    public OTOSTuner() {
        super("OTOS Tuner", "A procedure for tuning the OTOS localizer.");
    }

    @Override
    public void run() throws InterruptedException {
        Inputs inputs = inputs("Setup", "Set OTOS HardwareMap Name");
        Inputs.Field<String> name = inputs.s("HardwareMap Name").withDefault("otos");
        awaitInputs(inputs);

        Inputs scalar = inputs(
                "Scalar Identification",
                "Set the distance you will push your robot forward in inches and the number of full rotations for the angular test"
        );
        Inputs.Field<Double> distance = scalar.d("Distance to push robot").withDefault(48.0);
        Inputs.Field<Integer> turns = scalar.i("Full rotations").withDefault(10);
        awaitInputs(scalar);

        if (!(distance.get() > 0.0)) {
            abort("Enter a positive push distance in inches.");
            return;
        }
        if (turns.get() <= 0) {
            abort("Enter a positive number of full rotations.");
            return;
        }

        Double angularScalar = runOpMode(new OTOSAngularScalar(name.get(), turns.get()));
        if (angularScalar == null) {
            abort("Angular scalar stage measured no rotation. Spin the robot " + turns.get() + " full rotations, then press Stop.");
            return;
        }
        if (outOfRange(angularScalar)) {
            abort("Angular scalar " + angularScalar + " out of range, run again.");
            return;
        }

        Double linearScalar = runOpMode(new OTOSLinearScalar(name.get(), distance.get()));
        if (linearScalar == null) {
            abort("Linear scalar stage measured no forward travel. Push the robot forward " + distance.get() + " inches, then press Stop.");
            return;
        }
        if (outOfRange(linearScalar)) {
            abort("Linear scalar " + linearScalar + " out of range, check push distance.");
            return;
        }

        List<Double> offsets = runOpMode(new OTOSOffsets(name.get(), linearScalar, angularScalar));
        if (offsets == null) {
            abort("Offset stage ended without a saved pose. Rotate the robot about 180 degrees around the robot center, then press Stop.");
            return;
        }

        result("name", name.get());
        result("linearScalar", linearScalar);
        result("angularScalar", angularScalar);
        result("xOffset", offsets.get(0));
        result("yOffset", offsets.get(1));

        code(Language.JAVA,"public static OTOSConfig localizerConfig = new OTOSConfig(c -> {\n" +
                "    c.name.set(\"" + name.get() + "\");\n" +
                "    c.linearScalar.set(" + linearScalar + ");\n" +
                "    c.angularScalar.set(" + angularScalar + ");\n" +
                "    c.offset.set(new Pose(" + offsets.get(0) + ", " + offsets.get(1) + "));\n" +
                "    c.linearUnit.set(DistanceUnit.INCH);\n" +
                "});");
    }

    private boolean outOfRange(double scalar) {
        return scalar < 0.873 || scalar > 1.127;
    }
}

class OTOSLinearScalar extends TuningOpMode<Double> {
    String name;
    double distance;

    public OTOSLinearScalar(String name, double distance) {
        super("Linear Scalar Identification",
                "Determines the linear scalar for the OTOS localizer. \n"
                        + "Push your robot forward " + distance + " inches, stop moving, then press Stop",
                true);
        this.name = name;
        this.distance = distance;
    }

    @Override
    protected Double runTuningOpMode() {
        OTOSConfig config = new OTOSConfig(c -> {
            c.name.set(name);
            c.linearUnit.set(DistanceUnit.INCH);
            c.linearScalar.set(1.0);
            c.angularScalar.set(1.0);
            c.offset.set(Pose.zero());
        });
        OTOSLocalizer localizer = new OTOSLocalizer(hardwareMap, config);
        localizer.setPose(Pose.zero());
        localizer.update();

        Pose position = null;

        waitForStart();
        while (!isStopRequested()) {
            localizer.update();
            position = localizer.pose();


        }

        if (position == null || Math.abs(position.x()) <= 1e-9) {
            return null;
        }

        return Math.abs(distance / position.x());
    }
}

class OTOSAngularScalar extends TuningOpMode<Double> {
    String name;
    int turns;
    double targetRadians;

    public OTOSAngularScalar(String name, int turns) {
        super("Angular Scalar Identification",
                "Determines the angular scalar for the OTOS localizer. \n"
                        + "Spin your robot " + turns + " full rotations, stop moving, then press Stop",
                true);
        this.name = name;
        this.turns = turns;
        this.targetRadians = turns * 2.0 * Math.PI;
    }

    @Override
    protected Double runTuningOpMode() {
        OTOSConfig config = new OTOSConfig(c -> {
            c.name.set(name);
            c.linearUnit.set(DistanceUnit.INCH);
            c.linearScalar.set(1.0);
            c.angularScalar.set(1.0);
            c.offset.set(Pose.zero());
        });
        OTOSLocalizer localizer = new OTOSLocalizer(hardwareMap, config);
        localizer.setPose(Pose.zero());
        localizer.update();

        waitForStart();

        localizer.update();
        double prevHeading = localizer.pose().heading();
        double totalHeading = 0.0;

        while (!isStopRequested()) {
            localizer.update();

            Pose position = localizer.pose();
            double currentHeading = position.heading();
            totalHeading += Angle.normalizeSigned(currentHeading - prevHeading);
            prevHeading = currentHeading;


        }

        if (Math.abs(totalHeading) <= 1e-9) {
            return null;
        }

        return Math.abs(targetRadians / totalHeading);
    }
}

class OTOSOffsets extends TuningOpMode<List<Double>> {
    String name;
    double linearScalar, angularScalar;

    public OTOSOffsets(String name, double linearScalar, double angularScalar) {
        super("OTOS Offset Identification",
                "Automatically identifies the X/Y offset for your OTOS localizer. \n"
                        + "Rotate the robot 180 degrees counterclockwise about the robot center without translating it, stop moving, then press Stop",
                true);
        this.name = name;
        this.linearScalar = linearScalar;
        this.angularScalar = angularScalar;
    }

    @Override
    protected List<Double> runTuningOpMode() {
        OTOSConfig config = new OTOSConfig(c -> {
            c.name.set(name);
            c.linearUnit.set(DistanceUnit.INCH);
            c.linearScalar.set(linearScalar);
            c.angularScalar.set(angularScalar);
            c.offset.set(Pose.zero());
        });
        OTOSLocalizer localizer = new OTOSLocalizer(hardwareMap, config);
        localizer.setPose(Pose.zero());
        localizer.update();

        Pose position = null;

        waitForStart();

        while (!isStopRequested()) {
            localizer.update();
            if (!isStopRequested()) {
                position = localizer.pose();
            }
            telemetry.addData("heading", localizer.pose().heading());
            telemetry.update();
        }

        if (position == null) {
            return null;
        }

        Vector2D offset = AutoOffsets.turnOffset(position);
        return List.of(offset.x(), offset.y());
    }
}
