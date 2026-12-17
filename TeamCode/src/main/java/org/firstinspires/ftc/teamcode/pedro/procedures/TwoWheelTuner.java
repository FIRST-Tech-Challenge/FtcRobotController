package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.TwoWheelConfig;
import com.pedropathing.revhub.localizers.TwoWheelLocalizer;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;
import java.util.function.Function;

public class TwoWheelTuner extends Procedure {

    Function<HardwareMap, Drivetrain> drivetrainFunction;

    public TwoWheelTuner() {
        super("Two Wheel Tuner", "A procedure for tuning the Two Wheel localizer.");
    }

    public TwoWheelTuner(Function<HardwareMap, Drivetrain> drivetrainFunction) {
        this();
        this.drivetrainFunction = drivetrainFunction;
    }

    @Override
    public void run() throws InterruptedException {
        Inputs setup = inputs("Setup", "Set encoder, IMU, and Control Hub orientation");
        Inputs.Field<String> forwardPodName = setup.s("Forward Encoder Motor Name").withDefault("lf");
        Inputs.Field<String> strafePodName = setup.s("Strafe Encoder Motor Name").withDefault("rr");
        Inputs.Field<String> imuName = setup.s("IMU HardwareMap Name").withDefault("imu");
        Inputs.Field<RevHubOrientationOnRobot.LogoFacingDirection> logoDirection =
                setup.e("Logo Facing Direction", RevHubOrientationOnRobot.LogoFacingDirection.class)
                        .withDefault(RevHubOrientationOnRobot.LogoFacingDirection.UP);
        Inputs.Field<RevHubOrientationOnRobot.UsbFacingDirection> usbDirection =
                setup.e("USB Facing Direction", RevHubOrientationOnRobot.UsbFacingDirection.class)
                        .withDefault(RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD);
        awaitInputs(setup);

        Inputs resolution = inputs("Encoder Resolution Identification", "Set the exact distance you will push the robot in inches");
        Inputs.Field<Double> distance = resolution.d("Distance").withDefault(48.0);
        awaitInputs(resolution);

        TwoWheelSetup values = new TwoWheelSetup(
                forwardPodName.get(),
                strafePodName.get(),
                imuName.get(),
                logoDirection.get(),
                usbDirection.get()
        );

        Double forwardTicksPerInchResult = runOpMode(new TwoWheelForwardResolution(values, distance.get()));
        Double strafeTicksPerInchResult = runOpMode(new TwoWheelStrafeResolution(values, distance.get()));

        if (forwardTicksPerInchResult == null || strafeTicksPerInchResult == null
                || forwardTicksPerInchResult == 0.0 || strafeTicksPerInchResult == 0.0) {
            abort("Encoder resolution measurement was zero. Complete both pushes before pressing Stop.");
            return;
        }

        double forwardTicksPerInch = forwardTicksPerInchResult;
        double strafeTicksPerInch = strafeTicksPerInchResult;

        double forwardTicksToInches = 1.0 / forwardTicksPerInch;
        double strafeTicksToInches = 1.0 / strafeTicksPerInch;

        boolean forwardPodReversed = runOpMode(
                new TwoWheelForwardDirection(values, forwardTicksToInches, strafeTicksToInches)
        );

        boolean strafePodReversed = runOpMode(
                new TwoWheelStrafeDirection(values, forwardTicksToInches, strafeTicksToInches)
        );

        boolean automaticOffsets = false;
        if (drivetrainFunction != null) {
            Inputs offsetsMethod = inputs("Offsets Method", "Spin the robot automatically or rotate it by hand");
            Inputs.Field<AutoOffsets.Method> method = offsetsMethod.e("Method", AutoOffsets.Method.class)
                    .withDefault(AutoOffsets.Method.AUTOMATIC);
            awaitInputs(offsetsMethod);
            automaticOffsets = method.get() == AutoOffsets.Method.AUTOMATIC;
        }

        List<Double> offsets;
        if (automaticOffsets) {
            Vector2D center = runOpMode(new AutoOffsets(
                    hardwareMap -> new TwoWheelLocalizer(hardwareMap, config(
                            values,
                            forwardTicksToInches,
                            strafeTicksToInches,
                            forwardPodReversed ? Encoder.REVERSE : Encoder.FORWARD,
                            strafePodReversed ? Encoder.REVERSE : Encoder.FORWARD,
                            0.0,
                            0.0
                    )),
                    drivetrainFunction
            ));
            offsets = List.of(center.y(), -center.x());
        } else {
            offsets = runOpMode(
                    new TwoWheelOffsets(
                            values,
                            forwardTicksToInches,
                            strafeTicksToInches,
                            forwardPodReversed,
                            strafePodReversed
                    )
            );
        }

        result("xPodName", values.forwardPodName);
        result("yPodName", values.strafePodName);
        result("imuName", values.imuName);
        result("logoDirection", values.logoDirection);
        result("usbDirection", values.usbDirection);
        result("forwardTicksPerInch", forwardTicksPerInch);
        result("strafeTicksPerInch", strafeTicksPerInch);
        result("forwardTicksToInches", forwardTicksToInches);
        result("strafeTicksToInches", strafeTicksToInches);
        result("xPodDirection", forwardPodReversed ? "REVERSED" : "FORWARD");
        result("yPodDirection", strafePodReversed ? "REVERSED" : "FORWARD");
        result("xPodOffset", offsets.get(0));
        result("yPodOffset", offsets.get(1));

        code(Language.JAVA,
                "public static TwoWheelConfig localizerConfig = new TwoWheelConfig(c -> {\n" +
                        "    c.xPodName.set(\"" + values.forwardPodName + "\");\n" +
                        "    c.yPodName.set(\"" + values.strafePodName + "\");\n" +
                        "    c.imuName.set(\"" + values.imuName + "\");\n" +
                        "    c.xPodOffset.set(" + offsets.get(0) + ");\n" +
                        "    c.yPodOffset.set(" + offsets.get(1) + ");\n" +
                        "    c.forwardTicksToInches.set(" + forwardTicksToInches + ");\n" +
                        "    c.strafeTicksToInches.set(" + strafeTicksToInches + ");\n" +
                        "    c.xPodDirection.set(" +
                        (forwardPodReversed ? "Encoder.REVERSE" : "Encoder.FORWARD") +
                        ");\n" +
                        "    c.yPodDirection.set(" +
                        (strafePodReversed ? "Encoder.REVERSE" : "Encoder.FORWARD") +
                        ");\n" +
                        "    c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(\n" +
                        "            RevHubOrientationOnRobot.LogoFacingDirection." + values.logoDirection.name() + ",\n" +
                        "            RevHubOrientationOnRobot.UsbFacingDirection." + values.usbDirection.name() + "\n" +
                        "    )));\n" +
                        "});"
        );
    }

    static TwoWheelConfig config(
            TwoWheelSetup values,
            double forwardTicksToInches,
            double strafeTicksToInches,
            double xPodDirection,
            double yPodDirection,
            double xPodOffset,
            double yPodOffset
    ) {
        return new TwoWheelConfig(c -> {
            c.xPodName.set(values.forwardPodName);
            c.yPodName.set(values.strafePodName);
            c.imuName.set(values.imuName);
            c.xPodOffset.set(xPodOffset);
            c.yPodOffset.set(yPodOffset);
            c.forwardTicksToInches.set(forwardTicksToInches);
            c.strafeTicksToInches.set(strafeTicksToInches);
            c.xPodDirection.set(xPodDirection);
            c.yPodDirection.set(yPodDirection);
            c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(values.logoDirection, values.usbDirection)));
        });
    }
}

class TwoWheelSetup {

    String forwardPodName;
    String strafePodName;
    String imuName;
    RevHubOrientationOnRobot.LogoFacingDirection logoDirection;
    RevHubOrientationOnRobot.UsbFacingDirection usbDirection;

    TwoWheelSetup(
            String forwardPodName,
            String strafePodName,
            String imuName,
            RevHubOrientationOnRobot.LogoFacingDirection logoDirection,
            RevHubOrientationOnRobot.UsbFacingDirection usbDirection
    ) {
        this.forwardPodName = forwardPodName;
        this.strafePodName = strafePodName;
        this.imuName = imuName;
        this.logoDirection = logoDirection;
        this.usbDirection = usbDirection;
    }
}

class TwoWheelForwardResolution extends TuningOpMode<Double> {

    TwoWheelSetup values;
    double distance;

    TwoWheelForwardResolution(TwoWheelSetup values, double distance) {
        super(
                "Forward Encoder Resolution Identification",
                "Push your robot forward " + distance + " inches exactly and then stop the Opmode",
                true
        );
        this.values = values;
        this.distance = distance;
    }

    @Override
    protected Double runTuningOpMode() {
        TwoWheelConfig config = TwoWheelTuner.config(
                values,
                1.0,
                1.0,
                Encoder.FORWARD,
                Encoder.FORWARD,
                0.0,
                0.0
        );

        TwoWheelLocalizer localizer = new TwoWheelLocalizer(hardwareMap, config);
        localizer.setPose(new Pose(0, 0));
        Pose position = null;

        waitForStart();
        while (!isStopRequested()) {
            localizer.update();
            position = localizer.pose();
            telemetry.addData("heading", localizer.pose().heading());
            telemetry.addData("pose", localizer.pose());
            telemetry.update();
        }

        if (position == null || position.x() == 0.0) {
            return null;
        }
        return Math.abs(position.x() / distance);
    }
}

class TwoWheelStrafeResolution extends TuningOpMode<Double> {

    TwoWheelSetup values;
    double distance;

    TwoWheelStrafeResolution(TwoWheelSetup values, double distance) {
        super(
                "Strafe Encoder Resolution Identification",
                "Push your robot left " + distance + " inches exactly and then stop the Opmode",
                true
        );
        this.values = values;
        this.distance = distance;
    }

    @Override
    protected Double runTuningOpMode() {
        TwoWheelConfig config = TwoWheelTuner.config(
                values,
                1.0,
                1.0,
                Encoder.FORWARD,
                Encoder.FORWARD,
                0.0,
                0.0
        );

        TwoWheelLocalizer localizer = new TwoWheelLocalizer(hardwareMap, config);
        localizer.setPose(new Pose(0, 0));
        Pose position = null;

        waitForStart();
        while (!isStopRequested()) {
            localizer.update();
            position = localizer.pose();
        }

        if (position == null || position.y() == 0.0) {
            return null;
        }
        return Math.abs(position.y() / distance);
    }
}

class TwoWheelForwardDirection extends TuningOpMode<Boolean> {

    TwoWheelSetup values;
    double forwardTicksToInches;
    double strafeTicksToInches;

    TwoWheelForwardDirection(TwoWheelSetup values, double forwardTicksToInches, double strafeTicksToInches) {
        super(
                "Forward Direction Identification",
                "Determines if your forward pod needs to be reversed.\n"
                        + "Push your robot forward and then stop the Opmode",
                true
        );
        this.values = values;
        this.forwardTicksToInches = forwardTicksToInches;
        this.strafeTicksToInches = strafeTicksToInches;
    }

    @Override
    protected Boolean runTuningOpMode() {
        TwoWheelConfig config = TwoWheelTuner.config(
                values,
                forwardTicksToInches,
                strafeTicksToInches,
                Encoder.FORWARD,
                Encoder.FORWARD,
                0.0,
                0.0
        );

        TwoWheelLocalizer localizer = new TwoWheelLocalizer(hardwareMap, config);
        localizer.setPose(new Pose(0, 0));

        waitForStart();
        double x = 0;
        while (!isStopRequested()) {
            localizer.update();
            if (!isStopRequested()) {
                x = localizer.pose().x();
            }
        }

        if (Math.abs(x) < 5) {
            throw new IllegalStateException("Push the robot forward at least 5 inches (" + x + " in).");
        }
        return x < 0;
    }
}

class TwoWheelStrafeDirection extends TuningOpMode<Boolean> {

    TwoWheelSetup values;
    double forwardTicksToInches;
    double strafeTicksToInches;

    TwoWheelStrafeDirection(TwoWheelSetup values, double forwardTicksToInches, double strafeTicksToInches) {
        super(
                "Strafe Direction Identification",
                "Determines if your strafe pod needs to be reversed.\n"
                        + "Push your robot left and then stop the Opmode",
                true
        );
        this.values = values;
        this.forwardTicksToInches = forwardTicksToInches;
        this.strafeTicksToInches = strafeTicksToInches;
    }

    @Override
    protected Boolean runTuningOpMode() {
        TwoWheelConfig config = TwoWheelTuner.config(
                values,
                forwardTicksToInches,
                strafeTicksToInches,
                Encoder.FORWARD,
                Encoder.FORWARD,
                0.0,
                0.0
        );

        TwoWheelLocalizer localizer = new TwoWheelLocalizer(hardwareMap, config);
        localizer.setPose(new Pose(0, 0));

        waitForStart();
        double y = 0;
        while (!isStopRequested()) {
            localizer.update();
            if (!isStopRequested()) {
                y = localizer.pose().y();
            }
        }

        if (Math.abs(y) < 5) {
            throw new IllegalStateException("Push the robot left at least 5 inches (" + y + " in).");
        }
        return y < 0;
    }
}

class TwoWheelOffsets extends TuningOpMode<List<Double>> {

    TwoWheelSetup values;
    double forwardTicksToInches;
    double strafeTicksToInches;
    boolean forwardPodReversed;
    boolean strafePodReversed;

    TwoWheelOffsets(
            TwoWheelSetup values,
            double forwardTicksToInches,
            double strafeTicksToInches,
            boolean forwardPodReversed,
            boolean strafePodReversed
    ) {
        super(
                "Two Wheel Offset Identification",
                "Automatically identifies the offsets for your Two Wheel localizer.\n"
                        + "Spin your robot in place about 180 degrees counterclockwise and then stop the Opmode",
                true
        );
        this.values = values;
        this.forwardTicksToInches = forwardTicksToInches;
        this.strafeTicksToInches = strafeTicksToInches;
        this.forwardPodReversed = forwardPodReversed;
        this.strafePodReversed = strafePodReversed;
    }

    @Override
    protected List<Double> runTuningOpMode() {
        TwoWheelConfig config = TwoWheelTuner.config(
                values,
                forwardTicksToInches,
                strafeTicksToInches,
                forwardPodReversed ? Encoder.REVERSE : Encoder.FORWARD,
                strafePodReversed ? Encoder.REVERSE : Encoder.FORWARD,
                0.0,
                0.0
        );

        TwoWheelLocalizer localizer = new TwoWheelLocalizer(hardwareMap, config);
        localizer.setPose(Pose.zero());
        localizer.update();

        waitForStart();

        localizer.setPose(Pose.zero());
        Pose position = Pose.zero();

        while (!isStopRequested()) {
            localizer.update();
            if (!isStopRequested()) {
                position = localizer.pose();
            }

            telemetry.addData("heading", localizer.pose().heading());
            telemetry.addData("pose", localizer.pose());
            telemetry.update();
        }

        Vector2D offset = AutoOffsets.turnOffset(position);
        return List.of(-offset.y(), offset.x());
    }
}
