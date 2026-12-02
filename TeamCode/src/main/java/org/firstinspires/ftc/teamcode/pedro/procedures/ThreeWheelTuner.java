package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.ThreeWheelConfig;
import com.pedropathing.revhub.localizers.ThreeWheelLocalizer;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.BuildConfig;
import org.firstinspires.ftc.teamcode.robot.RobotConstants;
import org.firstinspires.ftc.teamcode.pedro.procedures.ThreeWheelCapture.Reading;
import org.firstinspires.ftc.teamcode.pedro.procedures.ThreeWheelCapture.Step;

import java.io.IOException;
import java.util.List;
import java.util.Locale;

public class ThreeWheelTuner extends Procedure {
    static final String DIAGNOSTIC_TAG = "PedroCal";
    private static String leftEncoderName = RobotConstants.EncoderWheel.LEFT;
    private static String rightEncoderName = RobotConstants.EncoderWheel.RIGHT;
    private static String strafeEncoderName = RobotConstants.EncoderWheel.CENTER;
    private static String frontLeftName = RobotConstants.Wheel.FRONT_LEFT;
    private static String backLeftName = RobotConstants.Wheel.BACK_LEFT;
    private static String frontRightName = RobotConstants.Wheel.FRONT_RIGHT;
    private static String backRightName = RobotConstants.Wheel.BACK_RIGHT;

    private ThreeWheelStore store;
    private String profile;
    private List<ThreeWheelCapture> sets;
    private ThreeWheelCapture capture;

    public ThreeWheelTuner() {
        super("Three Wheel Tuner", "Tune three odometry pods");
    }

    @Override
    public void run() throws InterruptedException {
        synchronized (ThreeWheelTuner.class) {
            try {
                store = new ThreeWheelStore();
                profile = ThreeWheelStore.activeProfile();
                sets = store.load(profile);
                capture = sets.isEmpty() ? null : sets.get(0);
                runSession();
            } catch (IOException e) {
                RobotLog.ee(DIAGNOSTIC_TAG, "Save failed: %s", e.getMessage());
                abort("Could not save measurements. Reopen Three Wheel Tuner to check the last saved set.");
            } catch (com.google.gson.JsonParseException e) {
                RobotLog.ee(DIAGNOSTIC_TAG, "Could not open saved sets: %s", e.getMessage());
                abort("The Control Hub could not read the saved measurement sets.");
            }
        }
    }

    private void runSession() throws InterruptedException, IOException {
        if (capture == null) startSet();
        String notice = "";
        String nextAction = null;
        for (;;) {
            if (nextAction == null) {
                Inputs menu = screen("steps", capture.selected, "Three Wheel Tuner", notice, null);
                Inputs.Field<String> choice = menu.s("Action").withDefault(capture.selected.name());
                awaitInputs(menu);
                nextAction = choice.get();
            }
            String action = nextAction;
            nextAction = null;
            notice = "";
            if ("HISTORY".equals(action)) {
                showHistory();
                continue;
            }
            if ("SETUP".equals(action)) {
                Inputs setup = screen("new-set", Step.SETUP, "Start a new measurement set",
                        "The current set will stay in Past measurements.", null);
                Inputs.Field<String> choice = setup.s("Action").withDefault("back");
                awaitInputs(setup);
                if ("new".equals(choice.get())) startSet();
                continue;
            }
            if ("FINISH".equals(action) && allReadingsValid()) {
                notice = showResults();
                if (notice == null) return;
                continue;
            }

            Step step;
            try {
                step = Step.valueOf(action);
            } catch (IllegalArgumentException | NullPointerException e) {
                notice = "Choose a measurement card.";
                continue;
            }
            notice = step.blockedBy(capture);
            if (!notice.isEmpty()) continue;
            if (!step.isPush()) {
                notice = prerequisitesProblem(step);
                if (!notice.isEmpty()) continue;
            }
            capture.selected = step;
            save();
            nextAction = measureStep(step);
        }
    }

    private void startSet() throws InterruptedException, IOException {
        capture = readSetup();
        sets.add(0, capture);
        save();
    }

    private void save() throws IOException {
        store.save(profile, sets);
    }

    private boolean allReadingsValid() {
        for (Step step : Step.values()) {
            if (step != Step.SETUP && !capture.valid(step)) return false;
        }
        return true;
    }

    private Inputs screen(String phase, Step step, String title, String instruction, Reading pending) {
        return inputs(title, ThreeWheelPage.description(phase, step, capture, instruction, pending, null));
    }

    private void showHistory() throws InterruptedException {
        Inputs history = inputs("Past measurements",
                ThreeWheelPage.description("history", Step.SETUP, capture, "", null, sets));
        history.s("Action").withDefault("back");
        awaitInputs(history);
    }

    private ThreeWheelCapture readSetup() throws InterruptedException {
        Inputs setup = screen("setup", Step.SETUP, "Encoder Setup",
                "Set the motor ports that the three odometry encoders are plugged into.", null);
        Inputs.Field<String> leftEncoder = setup.s("Left Encoder Motor Name").withDefault(RobotConstants.EncoderWheel.LEFT);
        Inputs.Field<String> rightEncoder = setup.s("Right Encoder Motor Name").withDefault(RobotConstants.EncoderWheel.RIGHT);
        Inputs.Field<String> strafeEncoder = setup.s("Strafe Encoder Motor Name").withDefault(RobotConstants.EncoderWheel.CENTER);
        Inputs.Field<String> frontLeft = setup.s("Front Left Drive Motor Name").withDefault(RobotConstants.Wheel.FRONT_LEFT);
        Inputs.Field<String> backLeft = setup.s("Back Left Drive Motor Name").withDefault(RobotConstants.Wheel.BACK_LEFT);
        Inputs.Field<String> frontRight = setup.s("Front Right Drive Motor Name").withDefault(RobotConstants.Wheel.FRONT_RIGHT);
        Inputs.Field<String> backRight = setup.s("Back Right Drive Motor Name").withDefault(RobotConstants.Wheel.BACK_RIGHT);
        awaitInputs(setup);

        double distance;
        String instruction = "Set a positive push distance in inches. Keep the robot straight during each push.";
        do {
            Inputs resolution = screen("setup", Step.SETUP, "Encoder Resolution Identification", instruction, null);
            Inputs.Field<Double> pushDistance = resolution.d("Distance").withDefault(capture == null ? 48.0 : capture.distance);
            awaitInputs(resolution);
            distance = pushDistance.get();
            instruction = "Enter a positive distance in inches.";
        } while (!Double.isFinite(distance) || distance <= 0.0);

        Inputs reference = screen("setup", Step.SETUP, "Physical Reference Measurements",
                "Tape-measured values used to sanity check the results. Leave 0 to skip a check.", null);
        Inputs.Field<Double> podSeparation = reference.d("Distance between left and right pods (inches)").withDefault(0.0);
        Inputs.Field<Double> strafePodDistance = reference.d("Strafe pod distance from robot center (inches)").withDefault(0.0);
        awaitInputs(reference);

        ThreeWheelLog.add("New set: push %.1f in · pods %.2f in apart · strafe pod %.2f in from center · encoders L=%s R=%s S=%s",
                distance, podSeparation.get(), strafePodDistance.get(), leftEncoder.get(), rightEncoder.get(), strafeEncoder.get());
        return new ThreeWheelCapture(profile, List.of(leftEncoder.get(), rightEncoder.get(),
                strafeEncoder.get(), frontLeft.get(), backLeft.get(), frontRight.get(), backRight.get()),
                distance, podSeparation.get(), strafePodDistance.get(), BuildConfig.VERSION_NAME);
    }

    private String measureStep(Step step) throws InterruptedException, IOException {
        String notice = "";
        boolean reverse = false;
        for (;;) {
            Inputs prepare = screen("prepare", step, "Prepare " + step.label, notice, null);
            Inputs.Field<String> choice = prepare.s("Action").withDefault("start");
            Inputs.Field<String> direction = prepare.s("Direction").withDefault(reverse ? "reverse" : "normal");
            awaitInputs(prepare);
            if (!"start".equals(choice.get())) return nextCard(choice.get());
            reverse = step.isPush() && "reverse".equals(direction.get());
            applyPorts();
            Reading reading;
            try {
                reading = measure(step, reverse);
            } catch (RejectedMeasurement e) {
                notice = e.getMessage();
                RobotLog.ww(DIAGNOSTIC_TAG, "Retry %s: %s", step, notice);
                ThreeWheelLog.add("%s rejected: %s", step.label, notice);
                continue;
            }
            Inputs review = screen("review", step, "Review " + step.label, "", reading);
            Inputs.Field<String> decision = review.s("Action").withDefault("save");
            awaitInputs(review);
            if ("restart".equals(decision.get())) { ThreeWheelLog.add("%s: restarted, reading not kept", step.label); continue; }
            if (!"save".equals(decision.get())) return nextCard(decision.get());
            capture.accept(step, reading);
            capture.complete = allReadingsValid() && geometryProblem() == null;
            save();
            RobotLog.ii(DIAGNOSTIC_TAG, "SAVED %s: %s", step, reading.summary);
            ThreeWheelLog.add("%s saved: %s", step.label, reading.summary);
            return null;
        }
    }

    private static String nextCard(String action) {
        return action != null && action.startsWith("card:") ? action.substring("card:".length()) : null;
    }

    private void applyPorts() {
        leftEncoderName = capture.ports.get(0);
        rightEncoderName = capture.ports.get(1);
        strafeEncoderName = capture.ports.get(2);
        frontLeftName = capture.ports.get(3);
        backLeftName = capture.ports.get(4);
        frontRightName = capture.ports.get(5);
        backRightName = capture.ports.get(6);
    }

    private ResolutionMeasurement push(Step step) {
        return capture.readings.get(step).push;
    }

    private List<Double> offset(Step step) {
        return capture.readings.get(step).offset;
    }

    private double forward() {
        return (1.0 / push(Step.LEFT).ticksPerInch + 1.0 / push(Step.RIGHT).ticksPerInch) / 2.0;
    }

    private double lateral() { return 1.0 / push(Step.STRAFE).ticksPerInch; }

    private String prerequisitesProblem(Step step) {
        applyPorts();
        String problem = ThreeWheelChecks.tpiFlaw(leftEncoderName, rightEncoderName, strafeEncoderName,
                push(Step.LEFT), push(Step.RIGHT), push(Step.STRAFE));
        if (problem == null && step == Step.TURN) {
            problem = ThreeWheelChecks.offsetStageFlaw(offset(Step.LEFT_OFFSET), offset(Step.RIGHT_OFFSET));
        }
        return problem == null ? "" : problem;
    }

    private Reading measure(Step step, boolean reverse) throws InterruptedException, RejectedMeasurement {
        if (step.isPush()) {
            String pod = step == Step.STRAFE ? "Strafe" : step == Step.LEFT ? "Left" : "Right";
            ThreeWheelResolution attempt = new ThreeWheelResolution(pod, capture.distance, reverse);
            ResolutionMeasurement value = runOpMode(attempt);
            if (value == null) throw new RejectedMeasurement("No usable movement was captured. Restart this step.");
            String problem = ThreeWheelChecks.resolutionFlaw(pod, capture.ports.get(step.ordinal() - 1),
                    value, capture.distance, attempt.pushDirection);
            if (problem != null) throw new RejectedMeasurement(problem);
            return new Reading(ThreeWheelCapture.describePush(value, capture.distance), value, null, null);
        }

        ResolutionMeasurement left = push(Step.LEFT);
        ResolutionMeasurement right = push(Step.RIGHT);
        ResolutionMeasurement strafe = push(Step.STRAFE);
        if (step != Step.TURN) {
            List<Double> value = runOpMode(new ThreeWheelOffsets(step == Step.LEFT_OFFSET,
                    forward(), lateral(), left.direction, right.direction, strafe.direction));
            if (value == null) throw new RejectedMeasurement("No usable offset was captured. Restart this step.");
            return new Reading(ThreeWheelCapture.describeOffset(value), null, value, null);
        }

        ThreeWheelConfig config = config(true, forward(), lateral(), left.direction, right.direction, strafe.direction);
        config.leftPodY.set(offset(Step.LEFT_OFFSET).get(0));
        config.rightPodY.set(offset(Step.RIGHT_OFFSET).get(0));
        config.turnTicksToRadians.set(forward());
        ThreeWheelTurn attempt = new ThreeWheelTurn(config);
        Double value = runOpMode(attempt);
        String heading = attempt.reportedDegrees == null ? "No heading sample was captured."
                : String.format(Locale.ROOT, "Measured heading %+.1f°.", attempt.reportedDegrees);
        if (value == null) throw new RejectedMeasurement("Turn ended without positive rotation. " + heading);
        String problem = ThreeWheelChecks.turnFlaw(value, forward());
        if (problem != null) throw new RejectedMeasurement(problem + " " + heading);
        return new Reading(heading + String.format(Locale.ROOT, " Multiplier %.8f", value), null, null, value);
    }

    private static final class RejectedMeasurement extends Exception {
        RejectedMeasurement(String message) { super(message); }
    }

    private double strafeX() {
        return (offset(Step.LEFT_OFFSET).get(1) + offset(Step.RIGHT_OFFSET).get(1))
                / 2.0 * capture.readings.get(Step.TURN).multiplier / lateral();
    }

    private String geometryProblem() {
        return ThreeWheelChecks.geometryFlaw(strafeX(), offset(Step.LEFT_OFFSET).get(0),
                offset(Step.RIGHT_OFFSET).get(0), capture.podSeparation, capture.strafePodDistance);
    }

    private String showResults() {
        applyPorts();
        String geometryProblem = geometryProblem();
        if (geometryProblem != null) return geometryProblem;
        ResolutionMeasurement left = push(Step.LEFT);
        ResolutionMeasurement right = push(Step.RIGHT);
        ResolutionMeasurement strafe = push(Step.STRAFE);
        double leftTicksPerInch = left.ticksPerInch;
        double rightTicksPerInch = right.ticksPerInch;
        double strafeTicksPerInch = strafe.ticksPerInch;
        double forward = forward();
        double lateral = lateral();
        double forwardTicksPerInch = 1.0 / forward;
        List<Double> leftOffsets = offset(Step.LEFT_OFFSET);
        List<Double> rightOffsets = offset(Step.RIGHT_OFFSET);
        double turn = capture.readings.get(Step.TURN).multiplier;
        double strafeX = strafeX();


        result("leftEncoderName", leftEncoderName);
        result("rightEncoderName", rightEncoderName);
        result("strafeEncoderName", strafeEncoderName);
        result("leftPodY", leftOffsets.get(0));
        result("rightPodY", rightOffsets.get(0));
        result("strafePodX", strafeX);
        result("leftTicksPerInch", leftTicksPerInch);
        result("rightTicksPerInch", rightTicksPerInch);
        result("forwardTicksPerInch", forwardTicksPerInch);
        result("strafeTicksPerInch", strafeTicksPerInch);
        result("forwardTicksToInches", forward);
        result("strafeTicksToInches", lateral);
        result("turnTicksToRadians", turn);
        result("leftEncoderDirection", direction(left.direction));
        result("rightEncoderDirection", direction(right.direction));
        result("strafeEncoderDirection", direction(strafe.direction));
        result("podSeparation", Math.abs(leftOffsets.get(0) - rightOffsets.get(0)));
        result("turnToForwardRatio", turn / forward);
        result("offsetStageStrafeTravel", (leftOffsets.get(1) + rightOffsets.get(1)) / 2.0);

        code(Language.JAVA,
                "public static ThreeWheelConfig localizerConfig = new ThreeWheelConfig(c -> {\n" +
                        "    c.leftEncoderName.set(\"" + leftEncoderName + "\");\n" +
                        "    c.rightEncoderName.set(\"" + rightEncoderName + "\");\n" +
                        "    c.strafeEncoderName.set(\"" + strafeEncoderName + "\");\n" +
                        "    c.leftPodY.set(" + leftOffsets.get(0) + ");\n" +
                        "    c.rightPodY.set(" + rightOffsets.get(0) + ");\n" +
                        "    c.strafePodX.set(" + strafeX + ");\n" +
                        "    c.forwardTicksToInches.set(" + forward + ");\n" +
                        "    c.strafeTicksToInches.set(" + lateral + ");\n" +
                        "    c.turnTicksToRadians.set(" + turn + ");\n" +
                        "    c.leftEncoderDirection.set(" + direction(left.direction) + ");\n" +
                        "    c.rightEncoderDirection.set(" + direction(right.direction) + ");\n" +
                        "    c.strafeEncoderDirection.set(" + direction(strafe.direction) + ");\n" +
                        "});");
        return null;
    }

    static String direction(double direction) {
        return direction == Encoder.REVERSE ? "Encoder.REVERSE" : "Encoder.FORWARD";
    }

    static ThreeWheelConfig config(boolean left, double forward, double strafe,
                                   double leftDirection, double rightDirection, double strafeDirection) {
        return new ThreeWheelConfig(c -> {
            c.leftEncoderName.set(leftEncoderName);
            c.rightEncoderName.set(rightEncoderName);
            c.strafeEncoderName.set(strafeEncoderName);
            c.leftPodY.set(left ? 0.0 : 1.0);
            c.rightPodY.set(left ? -1.0 : 0.0);
            c.strafePodX.set(0.0);
            c.forwardTicksToInches.set(forward);
            c.strafeTicksToInches.set(strafe);
            c.turnTicksToRadians.set(0.0);
            c.leftEncoderDirection.set(leftDirection);
            c.rightEncoderDirection.set(rightDirection);
            c.strafeEncoderDirection.set(strafeDirection);
        });
    }

    /** Raw pod counts (motor direction applied, as Pedro reads them before its own direction setting). */
    static long[] rawCounts(HardwareMap map, ThreeWheelConfig config) {
        String[] names = {config.leftEncoderName.get(), config.rightEncoderName.get(), config.strafeEncoderName.get()};
        long[] out = new long[3];
        for (int i = 0; i < 3; i++) {
            DcMotorEx motor = map.get(DcMotorEx.class, names[i]);
            long position = motor.getCurrentPosition();
            out[i] = motor.getDirection() == DcMotorSimple.Direction.REVERSE ? -position : position;
        }
        return out;
    }

    static ThreeWheelLocalizer localizer(HardwareMap map, ThreeWheelConfig config) {
        for (LynxModule hub : map.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        for (String name : new String[]{frontLeftName, backLeftName, frontRightName, backRightName}) {
            DcMotorEx motor = map.tryGet(DcMotorEx.class, name);
            if (motor == null) {
                continue;
            }
            motor.setPower(0);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        return new ThreeWheelLocalizer(map, config);
    }
}

class ThreeWheelResolution extends TuningOpMode<ResolutionMeasurement> {
    private static final long DISPLAY_INTERVAL_NS = 250_000_000L;
    private static final long LOG_INTERVAL_NS = 1_000_000_000L;

    private final String pod;
    private final double distance;

    final String pushDirection;
    private final int normalSign;

    ThreeWheelResolution(String pod, double distance, boolean reverse) {
        super(pod + " Encoder Resolution and Direction",
                "After Start, push the robot " + (pushDirection(pod, reverse) + " ") +
                        distance + " inches exactly without turning. Stop moving, press Stop to save this measurement.", true);
        this.pod = pod;
        this.distance = distance;
        this.pushDirection = pushDirection(pod, reverse);
        this.normalSign = reverse ? -1 : 1;
    }

    private static String pushDirection(String pod, boolean reverse) {
        if (pod.equals("Strafe")) return reverse ? "right" : "left";
        return reverse ? "backward" : "forward";
    }

    @Override
    protected ResolutionMeasurement runTuningOpMode() {
        try {
            return measureResolution();
        } catch (RuntimeException e) {
            RobotLog.ee(ThreeWheelTuner.DIAGNOSTIC_TAG, "%s EXCEPTION %s", pod, e.toString());
            throw e;
        }
    }

    private ResolutionMeasurement measureResolution() {
        ThreeWheelConfig config = ThreeWheelTuner.config(!pod.equals("Right"), 1.0, 1.0,
                Encoder.FORWARD, Encoder.FORWARD, Encoder.FORWARD);
        String leftName = config.leftEncoderName.get();
        String rightName = config.rightEncoderName.get();
        String strafeName = config.strafeEncoderName.get();
        RobotLog.ii(ThreeWheelTuner.DIAGNOSTIC_TAG, "%s INIT distance=%.2f in L=%s R=%s S=%s",
                pod, distance, leftName, rightName, strafeName);

        ThreeWheelLocalizer localizer = ThreeWheelTuner.localizer(hardwareMap, config);
        localizer.setPose(new Pose(0, 0));
        DcMotorEx left = hardwareMap.get(DcMotorEx.class, leftName);
        DcMotorEx right = hardwareMap.get(DcMotorEx.class, rightName);
        DcMotorEx strafe = hardwareMap.get(DcMotorEx.class, strafeName);
        RobotLog.ii(ThreeWheelTuner.DIAGNOSTIC_TAG, "%s PORTS L=%s R=%s S=%s",
                pod, left.getConnectionInfo(), right.getConnectionInfo(), strafe.getConnectionInfo());

        long[] initialTicks = rawTicks(left, right, strafe);
        showSamples("Press START", new long[3], null, 0);
        waitForStart();
        if (isStopRequested()) {
            RobotLog.ww(ThreeWheelTuner.DIAGNOSTIC_TAG, "%s NO_SAMPLE stopped before sampling began", pod);
            return null;
        }

        long[] startTicks = rawTicks(left, right, strafe);
        RobotLog.ii(ThreeWheelTuner.DIAGNOSTIC_TAG, "%s START raw=L%d R%d S%d sinceInit=L%+d R%+d S%+d",
                pod, startTicks[0], startTicks[1], startTicks[2],
                startTicks[0] - initialTicks[0], startTicks[1] - initialTicks[1], startTicks[2] - initialTicks[2]);

        Pose position = null;
        Pose lastDisplayedPosition = new Pose(0, 0);
        int samples = 0;
        long[] liveDelta = new long[3];
        long startedAt = System.nanoTime();
        long nextDisplay = startedAt;
        long nextLog = startedAt;
        while (!isStopRequested()) {
            localizer.update();
            if (isStopRequested()) {
                break;
            }
            position = localizer.pose();
            samples++;

            // Use a low rate for independent hardware reads so the original localizer remains in control.
            long now = System.nanoTime();
            if (now - nextDisplay >= 0) {
                liveDelta = deltaFrom(rawTicks(left, right, strafe), startTicks);
                lastDisplayedPosition = position;
                showSamples("Push " + pushDirection + ", then STOP",
                        liveDelta, position, samples);
                nextDisplay = now + DISPLAY_INTERVAL_NS;
            }
            if (now - nextLog >= 0) {
                RobotLog.ii(ThreeWheelTuner.DIAGNOSTIC_TAG,
                        "%s SAMPLE n=%d rawDelta=L%+d R%+d S%+d pedroX=%+.2f pedroY=%+.2f",
                        pod, samples, liveDelta[0], liveDelta[1], liveDelta[2], position.x(), position.y());
                nextLog = now + LOG_INTERVAL_NS;
            }
        }

        long elapsedMs = (System.nanoTime() - startedAt) / 1_000_000L;
        if (position == null) {
            RobotLog.ww(ThreeWheelTuner.DIAGNOSTIC_TAG, "%s NO_SAMPLE after START elapsedMs=%d", pod, elapsedMs);
            return null;
        }

        boolean isStrafe = pod.equals("Strafe");
        double primary = isStrafe ? position.y() : position.x();
        double cross = isStrafe ? position.x() : position.y();
        double livePrimary = isStrafe ? lastDisplayedPosition.y() : lastDisplayedPosition.x();
        double liveCross = isStrafe ? lastDisplayedPosition.x() : lastDisplayedPosition.y();
        int primaryEncoder = isStrafe ? 2 : pod.equals("Right") ? 1 : 0;
        ResolutionMeasurement measured = ThreeWheelChecks.resolutionAtStop(
                distance, primary, cross, livePrimary, liveCross, liveDelta[primaryEncoder], normalSign);
        if (measured != null && primary == 0.0) {
            RobotLog.ww(ThreeWheelTuner.DIAGNOSTIC_TAG,
                    "%s STOP_SAMPLE_RESET preserving live primary=%+.2f raw=%+d",
                    pod, measured.primaryTicks, liveDelta[primaryEncoder]);
        }
        RobotLog.ii(ThreeWheelTuner.DIAGNOSTIC_TAG,
                "%s END n=%d ms=%d lastRawDelta=L%+d R%+d S%+d primary=%+.2f cross=%+.2f result=%s",
                pod, samples, elapsedMs, liveDelta[0], liveDelta[1], liveDelta[2],
                measured == null ? primary : measured.primaryTicks,
                measured == null ? cross : measured.crossTicks,
                measured == null ? "ZERO_NET" : "MEASURED");
        ThreeWheelLog.add("%s push END · pod travel L%+d R%+d S%+d ticks · %s", pod, liveDelta[0], liveDelta[1], liveDelta[2],
                measured == null ? "no usable movement" : String.format(Locale.ROOT, "%+.0f ticks over %.1f in = %.2f ticks/in",
                        measured.primaryTicks, distance, measured.ticksPerInch));
        return measured;
    }

    private void showSamples(String state, long[] rawDelta, Pose position, int samples) {
        telemetry.addData("Stage", "%s %.0f in", pod, distance);
        telemetry.addData("Action", state);
        telemetry.addData("Raw ticks", "L%+7d R%+7d S%+7d", rawDelta[0], rawDelta[1], rawDelta[2]);
        telemetry.addData("Pedro ticks", "X%+9.1f Y%+9.1f",
                position == null ? 0.0 : position.x(), position == null ? 0.0 : position.y());
        telemetry.addData("Samples", samples);
        telemetry.update();
    }

    private static long[] rawTicks(DcMotorEx left, DcMotorEx right, DcMotorEx strafe) {
        return new long[]{rawPosition(left), rawPosition(right), rawPosition(strafe)};
    }

    private static long rawPosition(DcMotorEx motor) {
        long position = motor.getCurrentPosition();
        return motor.getDirection() == DcMotorSimple.Direction.REVERSE ? -position : position;
    }

    private static long[] deltaFrom(long[] now, long[] start) {
        return new long[]{now[0] - start[0], now[1] - start[1], now[2] - start[2]};
    }
}


class ThreeWheelOffsets extends TuningOpMode<List<Double>> {

    boolean left;
    double forward;
    double strafe;
    double leftDirection;
    double rightDirection;
    double strafeDirection;

    ThreeWheelOffsets(boolean left, double forward, double strafe,
                      double leftDirection, double rightDirection, double strafeDirection) {
        super((left ? "Left" : "Right") + " Pod Offset Identification",
                "After Start, rotate exactly 180 degrees counterclockwise about the robot center. " +
                        "Keep that center fixed. Stop moving, press Stop to save this measurement.", true);
        this.left = left;
        this.forward = forward;
        this.strafe = strafe;
        this.leftDirection = leftDirection;
        this.rightDirection = rightDirection;
        this.strafeDirection = strafeDirection;
    }

    @Override
    protected List<Double> runTuningOpMode() {
        ThreeWheelConfig config = ThreeWheelTuner.config(left, forward, strafe,
                leftDirection, rightDirection, strafeDirection);
        ThreeWheelLocalizer localizer = ThreeWheelTuner.localizer(hardwareMap, config);
        localizer.setPose(new Pose(0, 0));
        localizer.update();
        Pose position = null;
        String side = left ? "Left" : "Right";

        waitForStart();
        long[] start = ThreeWheelTuner.rawCounts(hardwareMap, config);
        ThreeWheelLog.add("%s offset turn START · pod counts L%d R%d S%d", side, start[0], start[1], start[2]);
        long[] live = start.clone();
        long nextLog = System.nanoTime() + 1_000_000_000L;
        while (!isStopRequested()) {
            localizer.update();
            // Same guard as the pushes (#3703): a reading taken as Stop lands can come back as zero and
            // would corrupt the result, so a sample taken after Stop is never used.
            if (isStopRequested()) break;
            Pose sample = localizer.pose();
            // A hand turn can't move a pod inches between two reads a few milliseconds apart: a jump like
            // that is a bad read, so keep the last good pose and log it.
            if (position != null && (Math.abs(sample.x() - position.x()) > 2.0 || Math.abs(sample.y() - position.y()) > 2.0)) {
                ThreeWheelLog.add("%s offset turn: ignored a jump in one read (x%+.2f y%+.2f -> x%+.2f y%+.2f in)",
                        side, position.x(), position.y(), sample.x(), sample.y());
                continue;
            }
            position = sample;
            long now = System.nanoTime();
            if (now - nextLog >= 0) {
                live = ThreeWheelTuner.rawCounts(hardwareMap, config);
                ThreeWheelLog.add("%s offset turn SAMPLE · pod travel L%+d R%+d S%+d ticks · Pedro x%+.2f y%+.2f in",
                        side, live[0] - start[0], live[1] - start[1], live[2] - start[2], position.x(), position.y());
                nextLog = now + 1_000_000_000L;
            }
        }
        long[] end = live;
        long dl = end[0] - start[0], dr = end[1] - start[1], ds = end[2] - start[2];

        if (position == null) {
            ThreeWheelLog.add("%s offset turn END · pod travel L%+d R%+d S%+d ticks · no localizer sample", side, dl, dr, ds);
            return null;
        }
        ThreeWheelLog.add("%s offset turn END · last live pod travel L%+d R%+d S%+d ticks (L%+.2f R%+.2f in fwd, S%+.2f in side) · Pedro x%+.2f y%+.2f in · offset %+.2f in, strafe travel %+.2f in",
                side, dl, dr, ds, dl * forward * leftDirection, dr * forward * rightDirection, ds * strafe * strafeDirection,
                position.x(), position.y(), -position.x() / Math.PI, position.y() / Math.PI);
        return List.of(-position.x() / Math.PI, position.y() / Math.PI);
    }
}

class ThreeWheelTurn extends TuningOpMode<Double> {
    private final ThreeWheelConfig config;
    Double reportedDegrees;

    ThreeWheelTurn(ThreeWheelConfig config) {
        super("Turn Multiplier Identification",
                "After Start, rotate exactly 360 degrees counterclockwise. "
                        + "Stop moving, press Stop to save this measurement.", true);
        this.config = config;
    }

    @Override
    protected Double runTuningOpMode() {
        ThreeWheelLocalizer localizer = ThreeWheelTuner.localizer(hardwareMap, config);
        localizer.setPose(new Pose(0, 0));
        localizer.update();
        double startHeading = localizer.getTotalHeading();
        Double turned = null;
        long nextDisplay = System.nanoTime();

        waitForStart();
        long[] start = ThreeWheelTuner.rawCounts(hardwareMap, config);
        ThreeWheelLog.add("Turn START · pod counts L%d R%d S%d", start[0], start[1], start[2]);
        long[] live = start.clone();
        long nextLog = System.nanoTime() + 1_000_000_000L;
        while (!isStopRequested()) {
            localizer.update();
            if (isStopRequested()) {
                break;
            }
            turned = localizer.getTotalHeading() - startHeading;
            long now = System.nanoTime();
            if (now - nextLog >= 0) {
                live = ThreeWheelTuner.rawCounts(hardwareMap, config);
                ThreeWheelLog.add("Turn SAMPLE · pod travel L%+d R%+d S%+d ticks · heading %+.1f°",
                        live[0] - start[0], live[1] - start[1], live[2] - start[2], Math.toDegrees(turned));
                nextLog = now + 1_000_000_000L;
            }
            if (now >= nextDisplay) {
                telemetry.addData("Measured heading", "%+.1f°", Math.toDegrees(turned));
                telemetry.update();
                nextDisplay = now + 250_000_000L;
            }
        }

        if (turned == null || !Double.isFinite(turned)) {
            return null;
        }
        reportedDegrees = Math.toDegrees(turned);
        RobotLog.ii(ThreeWheelTuner.DIAGNOSTIC_TAG, "Turn END measuredHeading=%+.2f degrees",
                reportedDegrees);
        long[] end = live;
        ThreeWheelLog.add("Turn END · last live pod travel L%+d R%+d S%+d ticks · measured %+.1f° using pod spacing %.2f in (left %+.2f, right %+.2f)",
                end[0] - start[0], end[1] - start[1], end[2] - start[2], reportedDegrees,
                config.leftPodY.get() - config.rightPodY.get(), config.leftPodY.get(), config.rightPodY.get());
        if (turned <= 0.0) {
            return null;
        }
        return config.turnTicksToRadians.get() * (2.0 * Math.PI) / turned;
    }
}
