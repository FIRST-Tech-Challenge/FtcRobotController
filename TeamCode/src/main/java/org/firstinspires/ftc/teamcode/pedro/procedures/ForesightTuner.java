package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.pedropathing.utils.Angle;
import com.pedropathing.utils.Control;
import com.pedropathing.utils.Utils;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.*;
import java.util.function.Function;

import static com.pedropathing.utils.Utils.linearFit;
import static com.pedropathing.utils.Utils.quadraticFit;

public class ForesightTuner extends Procedure {
    private static final double MAX_HEADING_KP = 5;
    private static final double MAX_TRANSLATIONAL_KP = 3;

    Function<HardwareMap, Localizer> localizerFunction;
    Function<HardwareMap, Drivetrain> drivetrainFunction;

    public ForesightTuner(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction) {
        super("Foresight Tuner", "A procedure for tuning the Foresight Algorithm.");
        this.localizerFunction = localizerFunction;
        this.drivetrainFunction = drivetrainFunction;
    }

    @Override
    public void run() throws InterruptedException {
        List<Double> headingBraking = step(new HeadingBraking(localizerFunction, drivetrainFunction));
        if (headingBraking.size() < 2) abort("Heading Braking stopped before it finished. Run the tuner again.");
        double heading = step(new HeadingTuner(localizerFunction, drivetrainFunction));

        heading = measured("Heading Tuner", "heading kP", heading, MAX_HEADING_KP);
        double headingLinear = measured("Heading Braking", "the linear coefficient", headingBraking.get(0), false);
        double headingQuadratic = measured("Heading Braking", "the quadratic coefficient", headingBraking.get(1), false);

        Inputs distanceInput = inputs("Distance", "The distance to drive in inches for the Max Achievable Forward and Strafe Identifiers");
        Inputs.Field<Double> distance = distanceInput.d("Distance").withDefault(48.0);
        awaitInputs(distanceInput);

        double forwardVelocity = step(new ForwardVelocity(localizerFunction, drivetrainFunction, distance.get()));
        double strafeVelocity = step(new StrafeVelocity(localizerFunction, drivetrainFunction, headingLinear, headingQuadratic, heading, distance.get()));

        measured("Max Forward Velocity", "the max forward velocity", forwardVelocity, true);
        measured("Max Strafe Velocity", "the max strafe velocity", strafeVelocity, true);

        Inputs velocityInput = inputs("Velocity", "The velocity to drive to in inches for the Max Achievable Forward and Strafe Deceleration Identifiers");
        Inputs.Field<Double> velocity = velocityInput.d("Velocity").withDefault(30.0);
        awaitInputs(velocityInput);

        double forwardDeceleration = step(new ForwardDeceleration(localizerFunction, drivetrainFunction, Math.min(velocity.get(), 0.8 * forwardVelocity)));
        double strafeDeceleration = step(new StrafeDeceleration(localizerFunction, drivetrainFunction, headingLinear, headingQuadratic, heading, Math.min(velocity.get(), 0.8 * strafeVelocity)));

        Inputs distanceBrakingInput = inputs("Distance", "The distance to drive in inches for the Forward and Strafe Braking Identifiers. Distance must be at least 15 inches for accurate results.");
        Inputs.Field<Double> distanceBraking = distanceBrakingInput.d("Distance").withDefault(36.0);
        awaitInputs(distanceBrakingInput);
        double safeDistanceBraking = Math.max(distanceBraking.get(), 15.0);

        List<Double> forwardBraking = step(new ForwardBraking(localizerFunction, drivetrainFunction, headingLinear, headingQuadratic, heading, safeDistanceBraking));
        if (forwardBraking.size() < 2) abort("Forward Braking stopped before it finished. Run the tuner again.");
        List<Double> strafeBraking = step(new StrafeBraking(localizerFunction, drivetrainFunction, headingLinear, headingQuadratic, heading, safeDistanceBraking));
        if (strafeBraking.size() < 2) abort("Strafe Braking stopped before it finished. Run the tuner again.");

        double forwardLinear = forwardBraking.get(0);
        double forwardQuadratic = forwardBraking.get(1);
        double strafeLinear = strafeBraking.get(0);
        double strafeQuadratic = strafeBraking.get(1);

        List<Double> forwardTranslational = step(new ForwardTranslational(localizerFunction, drivetrainFunction));
        List<Double> strafeTranslational = step(new StrafeTranslational(localizerFunction, drivetrainFunction, headingLinear, headingQuadratic, heading));

        double forwardTranslationalPrimary = forwardTranslational.get(0);
        double forwardTranslationalSecondary = forwardTranslational.get(1);
        double coast = forwardTranslational.get(2);
        double brake = forwardTranslational.get(3);

        double strafeTranslationalPrimary = strafeTranslational.get(0);
        double strafeTranslationalSecondary = strafeTranslational.get(1);

        measured("Forward Deceleration", "the natural forward deceleration", forwardDeceleration, true);
        measured("Strafe Deceleration", "the natural strafe deceleration", strafeDeceleration, true);
        measured("Forward Braking", "the linear coefficient", forwardLinear, false);
        measured("Forward Braking", "the quadratic coefficient", forwardQuadratic, false);
        measured("Strafe Braking", "the linear coefficient", strafeLinear, false);
        measured("Strafe Braking", "the quadratic coefficient", strafeQuadratic, false);
        measured("Forward Translational", "the primary kP", forwardTranslationalPrimary, MAX_TRANSLATIONAL_KP);
        measured("Forward Translational", "the secondary kP", forwardTranslationalSecondary, MAX_TRANSLATIONAL_KP);
        measured("Strafe Translational", "the primary kP", strafeTranslationalPrimary, MAX_TRANSLATIONAL_KP);
        measured("Strafe Translational", "the secondary kP", strafeTranslationalSecondary, MAX_TRANSLATIONAL_KP);
        measured("Forward Translational", "coast kV", coast, false);
        measured("Forward Translational", "brake kV", brake, false);

        result("maxAchievableForwardVelocity", forwardVelocity);
        result("maxAchievableStrafeVelocity", strafeVelocity);
        result("naturalForwardDeceleration", forwardDeceleration);
        result("naturalStrafeDeceleration", strafeDeceleration);
        result("headingBrakingLinearCoefficient", headingLinear);
        result("headingBrakingQuadraticCoefficient", headingQuadratic);
        result("heading kP", heading);
        result("forwardBrakingLinearCoefficient", forwardLinear);
        result("forwardBrakingQuadraticCoefficient", forwardQuadratic);
        result("strafeBrakingLinearCoefficient", strafeLinear);
        result("strafeBrakingQuadraticCoefficient", strafeQuadratic);
        result("forwardTranslational Primary kP", forwardTranslationalPrimary);
        result("forwardTranslational Secondary kP", forwardTranslationalSecondary);
        result("strafeTranslational Primary kP", strafeTranslationalPrimary);
        result("strafeTranslational Secondary kP", strafeTranslationalSecondary);
        result("coast kV", coast);
        result("brake kV", brake);

        code(Language.JAVA,
        "public static ForesightConfig foresightConfig = new ForesightConfig(\n" +
                "            c -> {\n" +
                "                Controller primaryTranslationalForward = Controller.proportional("+forwardTranslationalPrimary+");\n" +
                "                Controller secondaryTranslationalForward = Controller.proportional("+forwardTranslationalSecondary+");\n" +
                "                Controller primaryTranslationalLateral = Controller.proportional("+strafeTranslationalPrimary+");\n" +
                "                Controller secondaryTranslationalLateral = Controller.proportional("+strafeTranslationalSecondary+");\n" +
                "\n" +
                "                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));\n" +
                "                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));\n" +
                "\n" +
                "                c.coast.set(Controller.proportionalFeedforward("+coast+"));\n" +
                "                c.brake.set(Controller.proportionalFeedforward("+brake+"));\n" +
                "\n" +
                "                c.headingFeedback.set(Controller.proportional("+heading+"));\n" +
                "                c.headingBrakeCoefficients.set(Vector2D.cartesian("+headingLinear+", "+headingQuadratic+"));\n" +
                "\n" +
                "                c.linearBrakeCoefficients.set(Matrix.diag("+forwardLinear+", "+strafeLinear+"));\n" +
                "                c.quadraticBrakeCoefficients.set(Matrix.diag("+forwardQuadratic+", "+strafeQuadratic+"));\n" +
                "\n" +
                "                c.maxAchievableForwardVelocity.set("+forwardVelocity+");\n" +
                "                c.maxAchievableStrafeVelocity.set("+strafeVelocity+");\n" +
                "                c.naturalForwardDeceleration.set("+forwardDeceleration+");\n" +
                "                c.naturalStrafeDeceleration.set("+strafeDeceleration+");\n" +
                "            }\n" +
                "    );");
    }

    /**
     * Runs one step. If it fails, the tuning stops with the step's name and reason instead of the
     * exception ending the procedure without a message.
     */
    private <T> T step(TuningOpMode<T> opMode) throws InterruptedException {
        try {
            return runOpMode(opMode);
        } catch (RuntimeException e) {
            abort(opMode.name + " failed: " + e.getMessage());
            throw e; // not reached: abort() throws
        }
    }

    /**
     * A measured value that later steps drive with, or that goes into the generated config. Stops the
     * tuning if it is NaN, infinite or negative, or zero where it must be positive. A NaN heading kP,
     * for example, made every power the braking steps sent NaN; CachedMotor ignores NaN powers, so the
     * motors kept their last power and the robot drove off.
     */
    private double measured(String step, String name, double value, boolean positive) throws InterruptedException {
        if (!Double.isFinite(value) || value < 0 || (positive && value == 0)) {
            abort(step + " measured " + name + " = " + value + ", which can't be used. Run the tuner again.");
        }
        return value;
    }

    private double measured(String step, String name, double value, double max) throws InterruptedException {
        measured(step, name, value, true);
        if (value > max) {
            abort(step + " measured " + name + " = " + value + ", which is too high. Check the localization and run the tuner again.");
        }
        return value;
    }

    static double headingPower(Localizer localizer, double headingLinear, double headingQuadratic, double headingKP) {
        double angularVel = localizer.velocity().omega;
        double brakeDist = headingLinear * angularVel +
                headingQuadratic * angularVel * angularVel * Math.signum(angularVel);
        double headingError = Angle.normalizeSigned(-localizer.pose().heading());
        double error = Angle.normalizeSigned(headingError - brakeDist);
        return Utils.clamp(Control.clampBrakingPower(headingKP * error / 2, angularVel, 0.3), -0.5, 0.5);
    }

    static double[] brakeFit(List<double[]> samples) {
        double[] c = quadraticFit(samples);
        if (c[0] >= 0 && c[1] >= 0) return c;

        boolean linear = c[0] >= 0;
        double sum = 0;
        double squares = 0;
        for (double[] sample : samples) {
            double x = linear ? sample[0] : sample[0] * sample[0];
            sum += x * sample[1];
            squares += x * x;
        }
        return linear ? new double[]{sum / squares, 0} : new double[]{0, sum / squares};
    }
}

class ForwardVelocity extends TuningOpMode<Double> {
    Function<HardwareMap, Localizer> localizerFunction;
    Function<HardwareMap, Drivetrain> drivetrainFunction;
    double distance;
    private final ArrayDeque<Double> velocities = new ArrayDeque<>();
    public static double RECORD_NUMBER = 10;

    public ForwardVelocity(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction, double distance) {
        super("Max Forward Velocity", "A tuner for finding the maximum achievable forward velocity. Point the robot at open space first. This will drive forward for " + distance + " inches and then likely drift past that position.", true);
        this.localizerFunction = localizerFunction;
        this.drivetrainFunction = drivetrainFunction;
        this.distance = distance;
    }

    @Override
    protected Double runTuningOpMode() throws InterruptedException {
        Localizer localizer = localizerFunction.apply(hardwareMap);
        Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

        boolean end = false;

        localizer.setPose(Pose.zero());
        localizer.update();

        DrivePowers power = new DrivePowers(1,0,0);

        for (int i = 0; i < RECORD_NUMBER; i++) {
            velocities.add(0.0);
        }

        Thread.sleep(1000);
        waitForStart();
        localizer.setPose(Pose.zero());
        localizer.update();
        MotionCheck check = new MotionCheck(true, 10);

        while (!end && !isStopRequested()) {
            localizer.update();
            check.check(localizer, drivetrain);
            if (Math.abs(localizer.pose().x()) > distance) {
                end = true;
                drivetrain.stop();
            } else {
                drivetrain.drive(power, true);
                double currentVelocity = Math.abs(localizer.twist().toVector2D().x());
                velocities.addLast(currentVelocity);
                velocities.removeFirst();
            }
        }

        drivetrain.stop();
        if (!end) throw new IllegalStateException("stopped before it finished");
        double average = 0;
        for (double velocity : velocities) {
                average += velocity;
        }
        average /= velocities.size();
        return average;
    }
}

class StrafeVelocity extends TuningOpMode<Double> {
    Function<HardwareMap, Localizer> localizerFunction;
    Function<HardwareMap, Drivetrain> drivetrainFunction;
    double distance;
    private final ArrayDeque<Double> velocities = new ArrayDeque<>();
    public static double RECORD_NUMBER = 10;
    private final double headingLinear;
    private final double headingQuadratic;
    private final double headingKP;

    public StrafeVelocity(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction,
                          double headingLinear, double headingQuadratic, double headingKP, double distance) {
        super("Max Strafe Velocity", "A tuner for finding the maximum achievable strafe velocity. Point the robot so its left side faces open space first. This will drive left for " + distance + " inches and then likely drift past that position.", true);
        this.localizerFunction = localizerFunction;
        this.drivetrainFunction = drivetrainFunction;
        this.headingLinear = headingLinear;
        this.headingQuadratic = headingQuadratic;
        this.headingKP = headingKP;
        this.distance = distance;
    }

    @Override
    protected Double runTuningOpMode() throws InterruptedException {
        Localizer localizer = localizerFunction.apply(hardwareMap);
        Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

        boolean end = false;

        localizer.setPose(Pose.zero());
        localizer.update();

        for (int i = 0; i < RECORD_NUMBER; i++) {
            velocities.add(0.0);
        }

        Thread.sleep(1000);
        waitForStart();
        localizer.setPose(Pose.zero());
        localizer.update();
        MotionCheck check = new MotionCheck(false, 10);

        while (!end && !isStopRequested()) {
            localizer.update();
            check.check(localizer, drivetrain);
            if (Math.abs(localizer.pose().y()) > distance) {
                end = true;
                drivetrain.stop();
            } else {
                drivetrain.drive(new DrivePowers(0, 1, ForesightTuner.headingPower(localizer, headingLinear, headingQuadratic, headingKP)), false);
                double currentVelocity = Math.abs(localizer.twist().toVector2D().y());
                velocities.addLast(currentVelocity);
                velocities.removeFirst();
            }
        }

        drivetrain.stop();
        if (!end) throw new IllegalStateException("stopped before it finished");
        double average = 0;
        for (double velocity : velocities) {
            average += velocity;
        }
        average /= velocities.size();
        return average;
    }
}

class ForwardDeceleration extends TuningOpMode<Double> {
    Function<HardwareMap, Localizer> localizerFunction;
    Function<HardwareMap, Drivetrain> drivetrainFunction;
    double velocity;

    private final ArrayList<Double> accelerations = new ArrayList<>();

    private double previousVelocity;
    private long previousTimeNano;
    private boolean stopping;

    public ForwardDeceleration(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction, double velocity) {
        super("Forward Deceleration", "A tuner for finding the deceleration of the robot when moving forward. This will move forward until it reaches " + velocity + " inches per second.", true);

        this.localizerFunction = localizerFunction;
        this.drivetrainFunction = drivetrainFunction;
        this.velocity = velocity;
    }

    @Override
    protected Double runTuningOpMode() throws InterruptedException {
        Localizer localizer = localizerFunction.apply(hardwareMap);
        Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

        accelerations.clear();
        previousVelocity = 0;
        previousTimeNano = 0;
        stopping = false;

        localizer.setPose(Pose.zero());
        localizer.update();

        DrivePowers power = new DrivePowers(1, 0, 0);
        Thread.sleep(1000);
        waitForStart();
        localizer.setPose(Pose.zero());
        localizer.update();
        MotionCheck check = new MotionCheck(true, 3);

        drivetrain.drive(power, false);

        while (!stopping && !isStopRequested()) {
            localizer.update();
            check.check(localizer, drivetrain);
            double currentVelocity = localizer.twist().toVector2D().x();
            if (Math.abs(currentVelocity) > velocity) {
                previousVelocity = currentVelocity;
                previousTimeNano = System.nanoTime();

                stopping = true;
                drivetrain.stop(false);
            } else {
                drivetrain.drive(power, false);
            }
        }

        boolean end = false;

        while (!end && !isStopRequested()) {
            localizer.update();
            drivetrain.stop(false);
            double currentVelocity = localizer.twist().toVector2D().x();
            long currentTimeNano = System.nanoTime();
            double dt = (currentTimeNano - previousTimeNano) / 1e9;

            if (dt > 0) {
                double acceleration = (currentVelocity - previousVelocity) / dt;
                accelerations.add(acceleration);
            }

            previousVelocity = currentVelocity;
            previousTimeNano = currentTimeNano;

            if (Math.abs(currentVelocity) <= 1) {
                end = true;
            }
        }

        drivetrain.stop(false);
        if (!end) throw new IllegalStateException("stopped before it finished");

        double average = 0;

        for (double acceleration : accelerations) {
            average += acceleration;
        }

        if (accelerations.isEmpty()) {
            return 0.0;
        }

        average /= accelerations.size();

        return Math.abs(average);
    }
}

class StrafeDeceleration extends TuningOpMode<Double> {
    Function<HardwareMap, Localizer> localizerFunction;
    Function<HardwareMap, Drivetrain> drivetrainFunction;
    double velocity;

    private final ArrayList<Double> accelerations = new ArrayList<>();

    private double previousVelocity;
    private long previousTimeNano;
    private boolean stopping;
    private final double headingLinear;
    private final double headingQuadratic;
    private final double headingKP;

    public StrafeDeceleration(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction,
                              double headingLinear, double headingQuadratic, double headingKP, double velocity) {
        super("Strafe Deceleration", "A tuner for finding the deceleration of the robot when moving laterally. This will drive left until it reaches " + velocity + " inches per second.", true);

        this.localizerFunction = localizerFunction;
        this.drivetrainFunction = drivetrainFunction;
        this.headingLinear = headingLinear;
        this.headingQuadratic = headingQuadratic;
        this.headingKP = headingKP;
        this.velocity = velocity;
    }

    @Override
    protected Double runTuningOpMode() throws InterruptedException {
        Localizer localizer = localizerFunction.apply(hardwareMap);
        Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

        accelerations.clear();
        previousVelocity = 0;
        previousTimeNano = 0;
        stopping = false;

        localizer.setPose(Pose.zero());
        localizer.update();

        DrivePowers power = new DrivePowers(0, 1, 0);
        Thread.sleep(1000);
        waitForStart();
        localizer.setPose(Pose.zero());
        localizer.update();
        MotionCheck check = new MotionCheck(false, 3);

        drivetrain.drive(power, false);

        while (!stopping && !isStopRequested()) {
            localizer.update();
            check.check(localizer, drivetrain);
            double currentVelocity = localizer.twist().toVector2D().y();
            if (Math.abs(currentVelocity) > velocity) {
                previousVelocity = currentVelocity;
                previousTimeNano = System.nanoTime();

                stopping = true;
                drivetrain.stop(false);
            } else {
                drivetrain.drive(new DrivePowers(0, 1, ForesightTuner.headingPower(localizer, headingLinear, headingQuadratic, headingKP)), false);
            }
        }

        boolean end = false;

        while (!end && !isStopRequested()) {
            drivetrain.stop(false);
            localizer.update();
            double currentVelocity = localizer.twist().toVector2D().y();
            long currentTimeNano = System.nanoTime();
            double dt = (currentTimeNano - previousTimeNano) / 1e9;

            if (dt > 0) {
                double acceleration = (currentVelocity - previousVelocity) / dt;
                accelerations.add(acceleration);
            }

            previousVelocity = currentVelocity;
            previousTimeNano = currentTimeNano;

            if (Math.abs(currentVelocity) <= 1) {
                end = true;
            }
        }

        drivetrain.stop(false);
        if (!end) throw new IllegalStateException("stopped before it finished");

        double average = 0;

        for (double acceleration : accelerations) {
            average += acceleration;
        }

        if (accelerations.isEmpty()) {
            return 0.0;
        }

        average /= accelerations.size();

        return Math.abs(average);
    }
}

class HeadingBraking extends TuningOpMode<List<Double>> {
    Function<HardwareMap, Localizer> localizerFunction;
    Function<HardwareMap, Drivetrain> drivetrainFunction;

    private static double[] POWERS;
    public static double MAX_BRAKE_TIME = 3; //seconds, the robot shouldn't take longer than this to brake

    public static int trials = 12;
    public static double maxPower = 1;
    public static double minPower = 0.2;
    public static double bias = 1.5; // how much it favors doing trials with higher powers
    public static double brakingPower = 0.001;

    private final ElapsedTime timer = new ElapsedTime();

    private final List<double[]> velocityToBrakingDistance = new ArrayList<>();
    private State state = State.DRIVE;
    private int iteration = 0;
    private int direction;
    private double power;

    private double startHeading;
    private double measuredVelocity;
    private int brakeLoops;
    private double totalHeading;
    private double previousHeading;
//    private VoltageSensor voltageSensor;

    public HeadingBraking(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction) {
        super("Heading Braking", "A tuner for finding the Heading Braking Coefficients. The robot will turn back at forth at various speed levels.", false);

        this.localizerFunction = localizerFunction;
        this.drivetrainFunction = drivetrainFunction;
    }

    @Override
    protected List<Double> runTuningOpMode() throws InterruptedException {
        Localizer localizer = localizerFunction.apply(hardwareMap);
        Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

        localizer.setPose(Pose.zero());
        localizer.update();

        List<Double> coefficients = Collections.emptyList();

        POWERS = biasedGradient(trials, maxPower, minPower, bias);

        Thread.sleep(1000);
        waitForStart();
        localizer.setPose(Pose.zero());
        localizer.update();
        timer.reset();

        while (state != State.DONE && !isStopRequested()) {
            localizer.update();
            double currentHeading = localizer.pose().heading();
            totalHeading += Angle.normalizeSigned(currentHeading - previousHeading);
            previousHeading = currentHeading;

            direction = (iteration % 2 == 0) ? 1 : -1;
            if (iteration < POWERS.length) {
                power = POWERS[iteration];
            }

//            if (state != State.DONE) {
//                double voltage = voltageSensor.getVoltage();
//                double duty = state == State.BRAKE ? -brakingPower * direction: power * direction;
//                double appliedVoltage = voltage * duty;
//            }

            switch (state) {
                case DRIVE: {
                    if (timer.seconds() > 2) {
                        startHeading = totalHeading;
                        measuredVelocity = Math.abs(localizer.velocity().omega);

                        drivetrain.drive(new DrivePowers(0.0, 0.0, -brakingPower * direction), false);
                        state = State.BRAKE;
                        brakeLoops = 0;
                        timer.reset();
                        break;
                    }
                    drivetrain.drive(new DrivePowers(0.0, 0.0, power * direction), false);
                    break;
                }
                case BRAKE: {
                    if (Math.abs(localizer.velocity().omega) > 0.05 && timer.seconds() < MAX_BRAKE_TIME) {
                        drivetrain.drive(new DrivePowers(0.0, 0.0, -brakingPower * direction), false);
                        brakeLoops++;
                        break;
                    }
                    if (brakeLoops == 0) {
                        drivetrain.stop();
                        throw new IllegalStateException("the robot was not turning when trial " + (iteration + 1)
                                + " started braking. Check the drive motors and that the localizer's heading updates.");
                    }

                    double endHeading = totalHeading;
                    double brakingDistance = Math.abs(endHeading - startHeading);

                    velocityToBrakingDistance.add(new double[]{measuredVelocity, brakingDistance});

                    iteration++;

                    if (iteration >= POWERS.length) {
                        drivetrain.stop();

                        double[] c = ForesightTuner.brakeFit(velocityToBrakingDistance);
                        coefficients = List.of(c[0], c[1]);

                        state = State.DONE;
                    } else {
                        timer.reset();
                        state = State.DRIVE;
                    }
                    break;
                }
                case DONE: {}
            }
        }


        return coefficients;
    }

    private enum State {
        DRIVE,
        BRAKE,
        DONE
    }

    private static double[] biasedGradient(
            int count,
            double max,
            double min,
            double bias
    ) {
        if (count < 2) return new double[]{  max};

        double[] values = new double[count];

        for (int i = 0; i < count; i++) {
            double t = (double) i / (count - 1);

            double curved = 1 - Math.pow(t, bias);

            values[i] = min + curved * (max - min);
        }

        return values;
    }
}

class HeadingTuner extends TuningOpMode<Double> {
    Function<HardwareMap, Localizer> localizerFunction;
    Function<HardwareMap, Drivetrain> drivetrainFunction;

    private static final double POWER = 0.4;
    private static final double RUNTIME = 1.2;
    private static final int SAMPLES = 15;
    public static double ALPHA = 12;

    private double tau;
    private double K;
    private double kV;
    private double kA;
    private double vMax = 0;
    private final List<Double> times = new ArrayList<>();
    private final List<Double> velocities = new ArrayList<>();
    private final ElapsedTime timer = new ElapsedTime();
    private boolean done = false;
    private double lastTime = 0.0;

    public HeadingTuner(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction) {
        super("Heading Tuner", "A tuner for finding the Heading Tuning Coefficients using system identification. This will spin the robot in place for a couple seconds.", false);
        this.localizerFunction = localizerFunction;
        this.drivetrainFunction = drivetrainFunction;
    }

    @Override
    protected Double runTuningOpMode() throws InterruptedException {
        Localizer localizer = localizerFunction.apply(hardwareMap);
        Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

        localizer.setPose(Pose.zero());
        localizer.update();

        times.clear();
        velocities.clear();
        done = false;
        vMax = 0;
        lastTime = 0.0;

        Thread.sleep(1000);
        waitForStart();
        localizer.setPose(Pose.zero());
        localizer.update();
        timer.reset();
        lastTime = timer.seconds();
        drivetrain.drive(new DrivePowers(0.0, 0.0, POWER), false);

        while (!done && !isStopRequested()) {
            double now = timer.seconds();
            double dt = now - lastTime;
            if (dt <= 0) dt = 1e-6;
            lastTime = now;

            localizer.update();

            if (!done) {
                times.add(timer.seconds());

                double turnVel = Math.abs(localizer.velocity().omega);
                vMax = Math.max(vMax, turnVel / POWER);

                velocities.add(turnVel);

                if (timer.seconds() >= RUNTIME) {
                    done = true;
                    systemIdentification();
                    drivetrain.drive(new DrivePowers(0.0, 0.0, 0.0), false);
                } else {
                    drivetrain.drive(new DrivePowers(0.0, 0.0, POWER), false);
                }
            }
        }

        drivetrain.drive(new DrivePowers(0.0, 0.0, 0.0), true);
        return calculatekP(ALPHA);
    }

    private double calculatekP(double alpha) {
        kV = 1 / K;
        kA = tau / K;
        return tau * alpha * alpha / K;
    }

    private void systemIdentification() {
        int N = times.size();
        if (N < 4) {
            throw new IllegalArgumentException("Failed calibration.");
        }

        int start = Math.max(0, N - SAMPLES);
        double samples = N - start;
        double sum = 0;
        for (int i = start; i < N; i++) sum += velocities.get(i);
        double A = sum / samples;
        this.K = A / POWER;

        List<Double> y = new ArrayList<>();
        List<Double> x = new ArrayList<>();
        for (int i = 0; i < N; i++) {
            double vel = velocities.get(i) / POWER;
            if (vel > 0.8 * K) continue;
            if (vel < 0.1 * K) continue;
            y.add(Math.log(K - vel));
            x.add(times.get(i));
        }
        double[] linReg = linearFit(
                x.toArray(new Double[0]),
                y.toArray(new Double[0])
        );
        // With fewer than two samples between 10% and 80% the slope is NaN, which `== 0` let through.
        if (x.size() < 2 || !Double.isFinite(linReg[1]) || linReg[1] >= 0) {
            throw new IllegalArgumentException("Failed calibration: only " + x.size()
                    + " samples while the robot sped up.");
        }
        this.tau = -1.0/linReg[1];
    }
}

class ForwardBraking extends TuningOpMode<List<Double>> {
    Function<HardwareMap, Localizer> localizerFunction;
    Function<HardwareMap, Drivetrain> drivetrainFunction;
    private final double headingLinear;
    private final double headingQuadratic;
    private final double headingKP;

    private double[] POWERS;
    public double MAX_BRAKE_TIME = 7.0;
    public int trials = 10;
    public double maxPower = 1;
    public double minPower = 0.35;
    public double bias = 1.5;
    public double brakingPower = 0.001;
    public double distance;
    public double IDLE_SECONDS = 1;
    /** Stops the robot if it gets this many inches past the test's ends. */
    public double OVERRUN = 24;
    /** Stops the robot if it drifts this many inches across the test's direction. */
    public double DRIFT = 48;

    private final ElapsedTime timer = new ElapsedTime();
    private final List<double[]> velocityToBrakingDistance = new ArrayList<>();
    private State state = State.DRIVE;
    private int iteration = 0;
    private int direction;
    private double power;
    private Vector2D startPosition;
    private double measuredVelocity;
    private int brakeLoops;

    public ForwardBraking(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction,
                          double headingLinear, double headingQuadratic, double headingKP, double distance) {
        super("Forward Braking", "A tuner for finding the Forward Braking Coefficients by driving forward and backward at various speeds. Please ensure that you have plenty of room at least " + distance + " inches ahead of the robot, but also tile space behind and laterally around the robot.", true);
        this.localizerFunction = localizerFunction;
        this.drivetrainFunction = drivetrainFunction;
        this.headingLinear = headingLinear;
        this.headingQuadratic = headingQuadratic;
        this.headingKP = headingKP;
        this.distance = distance;
    }

    @Override
    protected List<Double> runTuningOpMode() throws InterruptedException {
        Localizer localizer = localizerFunction.apply(hardwareMap);
        Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

        localizer.setPose(Pose.zero());
        localizer.update();

        POWERS = biasedGradient(trials, maxPower, minPower, bias);

        List<Double> coefficients = Collections.emptyList();

        Thread.sleep(1000);
        waitForStart();
        localizer.setPose(Pose.zero());
        localizer.update();
        timer.reset();
        MotionCheck check = new MotionCheck(true, 10);

        drivetrain.drive(new DrivePowers(maxPower,0,0), false);

        while (state != State.DONE && !isStopRequested()) {
            localizer.update();
            if (Math.abs(localizer.pose().x()) > distance + OVERRUN || localizer.pose().x() < -OVERRUN || Math.abs(localizer.pose().y()) > DRIFT) {
                drivetrain.stop();
                throw new IllegalStateException(String.format(Locale.US,
                        "stopped the robot at (%.0f, %.0f): more than %.0f in past the test's ends or %.0f in across them",
                        localizer.pose().x(), localizer.pose().y(), OVERRUN, DRIFT));
            }
            direction = (iteration % 2 == 0) ? 1 : -1;
            if (iteration < POWERS.length) {
                power = POWERS[iteration];
            }

            switch (state) {
                case DRIVE: {
                    check.check(localizer, drivetrain);
                    if ((direction > 0 && Math.abs(localizer.pose().x()) >= distance) || (direction < 0 && Math.abs(localizer.pose().x()) <= 12)) {
                        startPosition = localizer.pose().toVector2D();
                        measuredVelocity = localizer.velocity().toVector2D().magnitude();

                        brake(drivetrain, localizer);
                        state = State.BRAKE;
                        brakeLoops = 0;
                        timer.reset();
                        break;
                    }
                    drive(drivetrain, localizer);
                    break;
                }
                case BRAKE: {
                    if (localizer.velocity().toVector2D().x() * direction > 0.25 && timer.seconds() < MAX_BRAKE_TIME) {
                        brake(drivetrain, localizer);
                        brakeLoops++;
                        break;
                    }

                    collectTrialData(localizer, drivetrain);
                    break;
                }
                case WAIT: {
                    drivetrain.stop();
                    if (timer.seconds() > IDLE_SECONDS) {
                        state = State.DRIVE;
                        check.reset(localizer.pose(), direction);
                    }
                    break;
                }
                case DONE: {}
            }
        }

        if (state == State.DONE) {
            double[] c = ForesightTuner.brakeFit(velocityToBrakingDistance);
            coefficients = List.of(c[0], c[1]);
        }

        return coefficients;
    }

    private void drive(Drivetrain drivetrain, Localizer localizer) {
        drivetrain.drive(new DrivePowers(power * direction, 0.0, ForesightTuner.headingPower(localizer, headingLinear, headingQuadratic, headingKP)), false);
    }

    private void brake(Drivetrain drivetrain, Localizer localizer) {
        double headingPower = ForesightTuner.headingPower(localizer, headingLinear, headingQuadratic, headingKP);
        double brake = -brakingPower * direction;
        double minBrake = Math.abs(headingPower) + 0.001;

        if (direction > 0) {
            brake = Math.min(brake, -minBrake);
        } else {
            brake = Math.max(brake, minBrake);
        }

        drivetrain.drive(new DrivePowers(brake, 0, headingPower), false);
    }

    private void collectTrialData(Localizer localizer, Drivetrain drivetrain) {
        Vector2D endPosition = localizer.pose().toVector2D();
        double brakingDistance = endPosition.minus(startPosition).magnitude();

        velocityToBrakingDistance.add(new double[]{measuredVelocity, brakingDistance});

        iteration++;

        if (iteration >= POWERS.length) {
            drivetrain.stop();
            state = State.DONE;
        } else {
            state = State.WAIT;
            timer.reset();
        }
    }

    private enum State {
        DRIVE,
        BRAKE,
        WAIT,
        DONE
    }

    private static double[] biasedGradient(int count, double max, double min, double bias) {
        if (count < 2) return new double[]{max};
        double[] values = new double[count];
        for (int i = 0; i < count; i++) {
            double t = (double) i / (count - 1);
            double curved = 1 - Math.pow(t, bias);
            values[i] = min + curved * (max - min);
        }
        return values;
    }
}

class StrafeBraking extends TuningOpMode<List<Double>> {
    Function<HardwareMap, Localizer> localizerFunction;
    Function<HardwareMap, Drivetrain> drivetrainFunction;
    private final double headingLinear;
    private final double headingQuadratic;
    private final double headingKP;

    private double[] POWERS;
    public double MAX_BRAKE_TIME = 7.0;
    public int trials = 10;
    public double maxPower = 1;
    public double minPower = 0.4;
    public double bias = 1.5;
    public double brakingPower = 0.001;
    public double distance;
    public double IDLE_SECONDS = 1;
    /** Stops the robot if it gets this many inches past the test's ends. */
    public double OVERRUN = 24;
    /** Stops the robot if it drifts this many inches across the test's direction. */
    public double DRIFT = 48;

    private final ElapsedTime timer = new ElapsedTime();
    private final List<double[]> velocityToBrakingDistance = new ArrayList<>();
    private State state = State.DRIVE;
    private int iteration = 0;
    private int direction;
    private double power;
    private Vector2D startPosition;
    private double measuredVelocity;
    private int brakeLoops;

    public StrafeBraking(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction,
                         double headingLinear, double headingQuadratic, double headingKP, double distance) {
        super("Strafe Braking", "A tuner for finding the Strafe Braking Coefficients by strafing left and right at various speeds. Please ensure that you have plenty of room at least " + distance + " inches to the left and right of the robot and space in front and behind the robot.", true);
        this.localizerFunction = localizerFunction;
        this.drivetrainFunction = drivetrainFunction;
        this.headingLinear = headingLinear;
        this.headingQuadratic = headingQuadratic;
        this.headingKP = headingKP;
        this.distance = distance;
    }

    @Override
    protected List<Double> runTuningOpMode() throws InterruptedException {
        Localizer localizer = localizerFunction.apply(hardwareMap);
        Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

        localizer.setPose(Pose.zero());
        localizer.update();

        POWERS = biasedGradient(trials, maxPower, minPower, bias);

        List<Double> coefficients = Collections.emptyList();

        Thread.sleep(1000);
        waitForStart();
        localizer.setPose(Pose.zero());
        localizer.update();
        timer.reset();
        MotionCheck check = new MotionCheck(false, 10);

        drivetrain.drive(new DrivePowers(0,maxPower,0), false);

        while (state != State.DONE && !isStopRequested()) {
            localizer.update();
            if (Math.abs(localizer.pose().y()) > distance + OVERRUN || localizer.pose().y() < -OVERRUN || Math.abs(localizer.pose().x()) > DRIFT) {
                drivetrain.stop();
                throw new IllegalStateException(String.format(Locale.US,
                        "stopped the robot at (%.0f, %.0f): more than %.0f in past the test's ends or %.0f in across them",
                        localizer.pose().x(), localizer.pose().y(), OVERRUN, DRIFT));
            }
            direction = (iteration % 2 == 0) ? 1 : -1;
            if (iteration < POWERS.length) {
                power = POWERS[iteration];
            }

            switch (state) {
                case DRIVE: {
                    check.check(localizer, drivetrain);
                    if ((direction > 0 && Math.abs(localizer.pose().y()) > distance) ||
                            (direction < 0 && Math.abs(localizer.pose().y()) <= 6)) {
                        startPosition = localizer.pose().toVector2D();
                        measuredVelocity = localizer.velocity().toVector2D().magnitude();

                        brake(drivetrain, localizer);
                        state = State.BRAKE;
                        brakeLoops = 0;
                        timer.reset();
                        break;
                    }
                    drive(drivetrain, localizer);
                    break;
                }
                case BRAKE: {
                    if (localizer.velocity().toVector2D().y() * direction > 0.25 && timer.seconds() < MAX_BRAKE_TIME) {
                        brake(drivetrain, localizer);
                        brakeLoops++;
                        break;
                    }

                    collectTrialData(localizer, drivetrain);
                    break;
                }
                case WAIT: {
                    drivetrain.stop();
                    if (timer.seconds() > IDLE_SECONDS) {
                        state = State.DRIVE;
                        check.reset(localizer.pose(), direction);
                    }
                    break;
                }
                case DONE: {}
            }
        }

        if (state == State.DONE) {
            double[] c = ForesightTuner.brakeFit(velocityToBrakingDistance);
            coefficients = List.of(c[0], c[1]);
        }

        return coefficients;
    }

    private void drive(Drivetrain drivetrain, Localizer localizer) {
        drivetrain.drive(new DrivePowers(0.0, power * direction, ForesightTuner.headingPower(localizer, headingLinear, headingQuadratic, headingKP)), false);
    }

    private void brake(Drivetrain drivetrain, Localizer localizer) {
        double headingPower = ForesightTuner.headingPower(localizer, headingLinear, headingQuadratic, headingKP);
        double brake = -brakingPower * direction;
        double minBrake = Math.abs(headingPower) + 0.001;

        if (direction > 0) {
            brake = Math.min(brake, -minBrake);
        } else {
            brake = Math.max(brake, minBrake);
        }

        drivetrain.drive(new DrivePowers(0, brake, headingPower), false);
    }

    private void collectTrialData(Localizer localizer, Drivetrain drivetrain) {
        Vector2D endPosition = localizer.pose().toVector2D();
        double brakingDistance = endPosition.minus(startPosition).magnitude();

        velocityToBrakingDistance.add(new double[]{measuredVelocity, brakingDistance});

        iteration++;

        if (iteration >= POWERS.length) {
            drivetrain.stop();
            state = State.DONE;
        } else {
            state = State.WAIT;
            timer.reset();
        }
    }

    private enum State {
        DRIVE,
        BRAKE,
        WAIT,
        DONE
    }

    private static double[] biasedGradient(int count, double max, double min, double bias) {
        if (count < 2) return new double[]{max};
        double[] values = new double[count];
        for (int i = 0; i < count; i++) {
            double t = (double) i / (count - 1);
            double curved = 1 - Math.pow(t, bias);
            values[i] = min + curved * (max - min);
        }
        return values;
    }
}

class ForwardTranslational extends TuningOpMode<List<Double>> {
    Function<HardwareMap, Localizer> localizerFunction;
    Function<HardwareMap, Drivetrain> drivetrainFunction;

    public static double ALPHA_LARGE = 10.2;
    public static double ALPHA_SMALL = 6.2;
    private final double VEL_AGGRESSIVENESS = 0.85;
    private final double POWER = 0.4;
    private final double RUNTIME = 1.2;
    private final int SAMPLES = 15;

    private double tau;
    private double K;
    private double kV;
    private double kA;
    private double vMax = 0;
    private final List<Double> times = new ArrayList<>();
    private final List<Double> velocities = new ArrayList<>();
    private final ElapsedTime timer = new ElapsedTime();
    private boolean done = false;
    private double lastTime = 0.0;

    public ForwardTranslational(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction) {
        super("Forward Translational", "A tuner for finding the Forward Translational kP coefficients using system identification. This will move around 12-24 inches in front of the robot and then stop.", false);
        this.localizerFunction = localizerFunction;
        this.drivetrainFunction = drivetrainFunction;
    }

    @Override
    protected List<Double> runTuningOpMode() throws InterruptedException {
        Localizer localizer = localizerFunction.apply(hardwareMap);
        Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

        localizer.setPose(Pose.zero());
        localizer.update();

        times.clear();
        velocities.clear();
        done = false;
        vMax = 0;
        lastTime = 0.0;

        Thread.sleep(1000);
        waitForStart();
        localizer.setPose(Pose.zero());
        localizer.update();
        timer.reset();
        lastTime = timer.seconds();
        drivetrain.drive(new DrivePowers(POWER, 0.0, 0.0), false);

        while (!done && !isStopRequested()) {
            double now = timer.seconds();
            double dt = now - lastTime;
            if (dt <= 0) dt = 1e-6;
            lastTime = now;

            localizer.update();

            if (!done) {
                times.add(timer.seconds());

                double forwardVelocity = Math.abs(localizer.twist().toVector2D().x());
                vMax = Math.max(vMax, forwardVelocity / POWER);

                velocities.add(forwardVelocity);

                if (timer.seconds() >= RUNTIME) {
                    done = true;
                    systemIdentification();
                    drivetrain.drive(new DrivePowers(0.0, 0.0, 0.0), false);
                } else {
                    drivetrain.drive(new DrivePowers(POWER, 0.0, 0.0), false);
                }
            }
        }

        drivetrain.drive(new DrivePowers(0.0, 0.0, 0.0), true);

        double kP_large = calculatekP(ALPHA_LARGE);
        double kP_small = calculatekP(ALPHA_SMALL);

        //  kP_large, kP_small, coast kV, and brake kV (scaled by aggressiveness factor)
        return List.of(kP_large, kP_small, kV, kV * VEL_AGGRESSIVENESS);
    }

    private double calculatekP(double alpha) {
        kV = 1 / K;
        kA = tau / K;
        return tau * alpha * alpha / K;
    }

    private void systemIdentification() {
        int N = times.size();
        if (N < 4) {
            throw new IllegalArgumentException("Failed calibration.");
        }

        int start = Math.max(0, N - SAMPLES);
        double samples = N - start;
        double sum = 0;
        for (int i = start; i < N; i++) sum += velocities.get(i);
        double A = sum / samples;
        this.K = A / POWER;

        List<Double> y = new ArrayList<>();
        List<Double> x = new ArrayList<>();
        for (int i = 0; i < N; i++) {
            double vel = velocities.get(i) / POWER;
            if (vel > 0.8 * K) continue;
            if (vel < 0.1 * K) continue;
            y.add(Math.log(K - vel));
            x.add(times.get(i));
        }
        double[] linReg = linearFit(
                x.toArray(new Double[0]),
                y.toArray(new Double[0])
        );
        // With fewer than two samples between 10% and 80% the slope is NaN, which `== 0` let through.
        if (x.size() < 2 || !Double.isFinite(linReg[1]) || linReg[1] >= 0) {
            throw new IllegalArgumentException("Failed calibration: only " + x.size()
                    + " samples while the robot sped up.");
        }
        this.tau = -1.0/linReg[1];
    }
}

class StrafeTranslational extends TuningOpMode<List<Double>> {
    Function<HardwareMap, Localizer> localizerFunction;
    Function<HardwareMap, Drivetrain> drivetrainFunction;
    public static double ALPHA_LARGE = 10.2;
    public static double ALPHA_SMALL = 6.2;
    private final double POWER = 0.4;
    private final double RUNTIME = 1.2;
    private final int SAMPLES = 15;
    private final double headingLinear;
    private final double headingQuadratic;
    private final double headingKP;

    private double tau;
    private double K;
    private double kV;
    private double kA;
    private double vMax = 0;
    private final List<Double> times = new ArrayList<>();
    private final List<Double> velocities = new ArrayList<>();
    private final ElapsedTime timer = new ElapsedTime();
    private boolean done = false;
    private double lastTime = 0.0;

    public StrafeTranslational(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction,
                               double headingLinear, double headingQuadratic, double headingKP) {
        super("Strafe Translational", "A tuner for finding the Strafe Translational kP coefficients using system identification. This will move around 12-24 inches to the left and right of the robot and then stop.", false);
        this.localizerFunction = localizerFunction;
        this.drivetrainFunction = drivetrainFunction;
        this.headingLinear = headingLinear;
        this.headingQuadratic = headingQuadratic;
        this.headingKP = headingKP;
    }

    @Override
    protected List<Double> runTuningOpMode() throws InterruptedException {
        Localizer localizer = localizerFunction.apply(hardwareMap);
        Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

        localizer.setPose(Pose.zero());
        localizer.update();

        times.clear();
        velocities.clear();
        done = false;
        vMax = 0;
        lastTime = 0.0;

        Thread.sleep(1000);
        waitForStart();
        localizer.setPose(Pose.zero());
        localizer.update();
        timer.reset();
        lastTime = timer.seconds();
        drivetrain.drive(new DrivePowers(0.0, POWER, 0.0), false);

        while (!done && !isStopRequested()) {
            double now = timer.seconds();
            double dt = now - lastTime;
            if (dt <= 0) dt = 1e-6;
            lastTime = now;

            localizer.update();

            if (!done) {
                times.add(timer.seconds());

                double lateralVelocity = Math.abs(localizer.twist().toVector2D().y());
                vMax = Math.max(vMax, lateralVelocity / POWER);

                velocities.add(lateralVelocity);

                if (timer.seconds() >= RUNTIME) {
                    done = true;
                    systemIdentification();
                    drivetrain.drive(new DrivePowers(0.0, 0.0, 0.0), false);
                } else {
                    drivetrain.drive(new DrivePowers(0.0, POWER, ForesightTuner.headingPower(localizer, headingLinear, headingQuadratic, headingKP)), false);
                }
            }
        }

        drivetrain.drive(new DrivePowers(0.0, 0.0, 0.0), true);

        double kP_large = calculatekP(ALPHA_LARGE);
        double kP_small = calculatekP(ALPHA_SMALL);

        return List.of(kP_large, kP_small);
    }

    private double calculatekP(double alpha) {
        kV = 1 / K;
        kA = tau / K;
        return tau * alpha * alpha / K;
    }

    private void systemIdentification() {
        int N = times.size();
        if (N < 4) {
            throw new IllegalArgumentException("Failed calibration.");
        }

        int start = Math.max(0, N - SAMPLES);
        double samples = N - start;
        double sum = 0;
        for (int i = start; i < N; i++) sum += velocities.get(i);
        double A = sum / samples;
        this.K = A / POWER;

        List<Double> y = new ArrayList<>();
        List<Double> x = new ArrayList<>();
        for (int i = 0; i < N; i++) {
            double vel = velocities.get(i) / POWER;
            if (vel > 0.8 * K) continue;
            if (vel < 0.1 * K) continue;
            y.add(Math.log(K - vel));
            x.add(times.get(i));
        }
        double[] linReg = linearFit(
                x.toArray(new Double[0]),
                y.toArray(new Double[0])
        );
        // With fewer than two samples between 10% and 80% the slope is NaN, which `== 0` let through.
        if (x.size() < 2 || !Double.isFinite(linReg[1]) || linReg[1] >= 0) {
            throw new IllegalArgumentException("Failed calibration: only " + x.size()
                    + " samples while the robot sped up.");
        }
        this.tau = -1.0/linReg[1];
    }
}

class MotionCheck {
    private static final double PROGRESS_SECONDS = 2;
    private static final double PROGRESS_INCHES = 1;
    private static final double WRONG_AXIS_INCHES = 12;
    private static final double DIRECTION_SECONDS = 0.3;
    private static final double DIRECTION_INCHES = 2;

    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime progressTimer = new ElapsedTime();
    private final boolean forward;
    private final double maxSeconds;
    private Pose start;
    private int direction;
    private double furthest;
    private boolean directionChecked;

    MotionCheck(boolean forward, double maxSeconds) {
        this.forward = forward;
        this.maxSeconds = maxSeconds;
        reset(Pose.zero(), 1);
    }

    void reset(Pose start, int direction) {
        this.start = start;
        this.direction = direction;
        furthest = 0;
        directionChecked = false;
        timer.reset();
        progressTimer.reset();
    }

    void check(Localizer localizer, Drivetrain drivetrain) {
        Pose pose = localizer.pose();
        if (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y()) || !Double.isFinite(pose.heading())) {
            fail(drivetrain, "localizer returned " + pose + ", check the localizer config");
        }

        double main = (forward ? pose.x() - start.x() : pose.y() - start.y()) * direction;
        double cross = forward ? pose.y() - start.y() : pose.x() - start.x();
        Vector2D twist = localizer.twist().toVector2D();
        double velocity = (forward ? twist.x() : twist.y()) * direction;

        if (Math.abs(cross) > Math.max(WRONG_AXIS_INCHES, Math.abs(main))) {
            fail(drivetrain, "robot moved along the wrong axis, check pod ports and directions");
        }

        if (!directionChecked && (timer.seconds() > DIRECTION_SECONDS || Math.abs(main) > DIRECTION_INCHES)) {
            if (velocity < -1) {
                fail(drivetrain, "robot moved the wrong way, check motor directions and rollers");
            }
            if (velocity > 1) directionChecked = true;
        }

        if (main > furthest + PROGRESS_INCHES) {
            furthest = main;
            progressTimer.reset();
        }
        if (progressTimer.seconds() > PROGRESS_SECONDS) {
            fail(drivetrain, "robot isn't moving, check motors and localizer");
        }
        if (timer.seconds() > maxSeconds) {
            fail(drivetrain, "robot took too long, check localizer");
        }
    }

    private void fail(Drivetrain drivetrain, String message) {
        drivetrain.stop();
        throw new IllegalStateException(message);
    }
}
