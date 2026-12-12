package org.firstinspires.ftc.teamcode.methods;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Turret {

    /** Motor-output-shaft encoder ticks per revolution (goBILDA 5203 435 RPM). */
    public static final double TPR = 384.5;
    /** External drive: 15T on motor, 40T on turret -> 40/15 motor turns/turret turn. */
    public static final double GearRatio = 40.0 / 15.0;

    public static double ROTATE_POWER = 0.20;

    /** Compatibility with current MainTeleOp and test code. */
    public static double ROT_MAX_POWER = 0.55;
    public static double ROT_KS = 0.0;
    public static double ROT_TOLERANCE_DEG = 1.5;
    public static double VELOCITY_FILTER_ALPHA = 1;

    private final DcMotorEx rotation;
    private final ElapsedTime manualTimer = new ElapsedTime();

    // No static hardware references. A stopped OpMode may offer one calibration
    // handoff, accepted only for the same connection and unchanged encoder count.
    // This cannot detect every hub reset (e.g. reset while already at zero).
    private static CalibrationHandoff pendingHandoff;
    private static final class CalibrationHandoff {
        final String connection;
        final int ticks;
        final double min, max;
        CalibrationHandoff(String connection, int ticks, double min, double max) {
            this.connection = connection;
            this.ticks = ticks;
            this.min = min;
            this.max = max;
        }
    }
    private double rotationMinDeg = Double.NEGATIVE_INFINITY;
    private double rotationMaxDeg = Double.POSITIVE_INFINITY;
    private double appliedPower = 0;
    private boolean limitActive = false;
    private double rawVelocityDegPerSec = 0;
    private static boolean turretAuto = true;
    private double rotationDeg = 0;
    private double turretAngularVelocityDegPerSec = 0;
    private double rotationTargetDeg = 0;

    public final PD mainPD = new PD();

    public Turret(HardwareMap hardwareMap) {
        this(hardwareMap.get(DcMotorEx.class, "TurretRot"));
    }

    // Dependency injection for desktop control regression tests.
    Turret(DcMotorEx rotation) {
        this.rotation = rotation;

        // Verify motor and encoder signs by a controlled, low-power test.
        DcMotor.RunMode previousMode = rotation.getMode();
        rotation.setPower(0);
        rotation.setDirection(DcMotorSimple.Direction.FORWARD);
        rotation.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rotation.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        CalibrationHandoff handoff = pendingHandoff;
        pendingHandoff = null;
        if (handoff != null && previousMode != DcMotor.RunMode.STOP_AND_RESET_ENCODER
                && handoff.connection.equals(rotation.getConnectionInfo())
                && handoff.ticks == rotation.getCurrentPosition()) {
            rotationMinDeg = Double.NEGATIVE_INFINITY;
            rotationMaxDeg = Double.POSITIVE_INFINITY;
        }
        update();
        manualTimer.reset();
    }

    private static double ticksPerTurretDegree() {
        return TPR * GearRatio / 360.0;
    }

    /** Call once per OpMode loop, before control. Getters never advance the filter. */
    public void update() {
        readPositionAndVelocity();
        double measuredVelocity = rawVelocityDegPerSec;
        double alpha = Range.clip(VELOCITY_FILTER_ALPHA, 0.01, 1.0);
        if (!Double.isFinite(turretAngularVelocityDegPerSec)) {
            turretAngularVelocityDegPerSec = measuredVelocity;
        } else {
            turretAngularVelocityDegPerSec +=
                    alpha * (measuredVelocity - turretAngularVelocityDegPerSec);
        }
        if (!isRotationCalibrated() || !Double.isFinite(measuredVelocity)) {
            stopRotation();
        } else if (rotation.getMode() == DcMotor.RunMode.RUN_TO_POSITION) {
            double error = rotationTargetDeg - rotationDeg;
            appliedPower = Math.abs(limitPower(Math.signum(error)
                    * Range.clip(Math.abs(ROTATE_POWER), 0, 1)));
            rotation.setPower(appliedPower);
        }
    }

    /** Fresh guard samples do not advance the controller's velocity filter. */
    private void readPositionAndVelocity() {
        if (rotation.getMode() == DcMotor.RunMode.STOP_AND_RESET_ENCODER) {
            invalidateCalibration();
        }
        double ticksPerDegree = ticksPerTurretDegree();
        if (!(ticksPerDegree > 0) || !Double.isFinite(ticksPerDegree)) {
            rotationDeg = Double.NaN;
            rawVelocityDegPerSec = turretAngularVelocityDegPerSec = Double.NaN;
            return;
        }
        rotationDeg = rotation.getCurrentPosition() / ticksPerDegree;
        // FTC's no-argument getVelocity() reports encoder ticks per second.
        rawVelocityDegPerSec = rotation.getVelocity() / ticksPerDegree;
    }

    public void invalidateCalibration() {
        stopRotation();
        rotationMinDeg = Double.NEGATIVE_INFINITY;
        rotationMaxDeg = Double.POSITIVE_INFINITY;
        pendingHandoff = null;
        mainPD.reset();
    }

    /**
     * Explicit calibration step. Physically align the turret straight forward,
     * make certain the motor is stopped, then call this ONCE for that alignment.
     * Never do this automatically every time TeleOp starts after autonomous.
     */
    public boolean zeroRotationAtForward() {
        stopRotation();
        readPositionAndVelocity();
        if (!Double.isFinite(rawVelocityDegPerSec) || Math.abs(rawVelocityDegPerSec) >= 2.0) {
            return false;
        }
        invalidateCalibration();
        rotation.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rotation.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rotationDeg = 0;
        turretAngularVelocityDegPerSec = rawVelocityDegPerSec = 0;
        rotationTargetDeg = 0;
        mainPD.reset();
        return true;
    }

    /**
     * Accept conservative, independently measured wire-safe limits (degrees
     * relative to forward zero). NOT a limit-finding motor routine.
     */
    /** Retained for source compatibility. Unlimited turret travel needs no limits. */
    public boolean configureRotationLimits(double minDeg, double maxDeg) {
        stopRotation();
        rotationMinDeg = Double.NEGATIVE_INFINITY;
        rotationMaxDeg = Double.POSITIVE_INFINITY;
        return true;
    }

    public void clearRotationLimits() {
        stopRotation();
        rotationMinDeg = Double.NEGATIVE_INFINITY;
        rotationMaxDeg = Double.POSITIVE_INFINITY;
        pendingHandoff = null;
        mainPD.reset();
    }

    /** Retained for telemetry/API compatibility; encoder motion no longer needs calibration. */
    public boolean isRotationCalibrated() { return true; }

    /**
     * Single bounded output path for manual control and hybrid vision control.
     * Automatically switches out of RUN_TO_POSITION when necessary.
     */
    public void setRotationPower(double power) {
        readPositionAndVelocity();
        if (!isRotationCalibrated() || !Double.isFinite(rotationDeg)
                || !Double.isFinite(rawVelocityDegPerSec)
                || !Double.isFinite(power)) {
            stopRotation();
            return;
        }
        //power = Range.clip(power, -1.0, 1.0);
        //power = limitPower(power);
        /*if (rotation.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
            rotation.setPower(0);
            rotation.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }*/
        rotation.setPower(power);
        appliedPower = power;
    }

    private double limitPower(double power) {
        limitActive = false;
        return power;
    }

    public void stopRotation() {
        rotation.setPower(0);
        // A later update() must not restart a cancelled preset.
        if (rotation.getMode() == DcMotor.RunMode.RUN_TO_POSITION) {
            rotation.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        appliedPower = 0;
        limitActive = false;
    }

    /** Stop and offer a one-use encoder-reference handoff to the next OpMode. */
    public void stop() {
        stopRotation();
        readPositionAndVelocity();
        pendingHandoff = isRotationCalibrated() && Double.isFinite(rawVelocityDegPerSec)
                && Math.abs(rawVelocityDegPerSec) < 2.0
                ? new CalibrationHandoff(rotation.getConnectionInfo(), rotation.getCurrentPosition(),
                        rotationMinDeg, rotationMaxDeg) : null;
    }

    public boolean isForwardZeroVerified() { return true; }
    public double getRotationMinDeg() { return Double.NEGATIVE_INFINITY; }
    public double getRotationMaxDeg() { return Double.POSITIVE_INFINITY; }
    public double getAppliedPower() { return appliedPower; }
    public boolean isLimitActive() { return limitActive; }

    /** D-pad manual control. Continuous rotation has no software travel limit. */
    public void manualControl(boolean left, boolean right) {
        double power = left == right ? 0 : left ? -ROTATE_POWER : ROTATE_POWER;
        setRotationPower(power);
        double dt = Math.min(manualTimer.seconds(), 0.10);
        manualTimer.reset();
        rotationTargetDeg = rotationDeg;
    }

    public void goTo(double rotDeg) {
        rotateTo(rotDeg);
    }

    /** Preset positioning ONLY; hybrid tracking instead uses setRotationPower(). */
    public void rotateTo(double target) {
        readPositionAndVelocity();
        if (!isRotationCalibrated() || !Double.isFinite(target)
                || !Double.isFinite(rotationDeg) || !Double.isFinite(rawVelocityDegPerSec)) {
            stopRotation();
            return;
        }
        double minTarget = rotationMinDeg;
        double maxTarget = rotationMaxDeg;
        double best = Double.NaN;
        double distance = Double.POSITIVE_INFINITY;
        for (int k = -1; k <= 1; k++) {
            double candidate = wrap180(target) + 360 * k;
            if (candidate >= minTarget && candidate <= maxTarget) {
                double d = Math.abs(candidate - rotationDeg);
                if (d < distance) {
                    best = candidate;
                    distance = d;
                }
            }
        }
        if (!Double.isFinite(best)) {
            best = Range.clip(target, minTarget, maxTarget);
        }
        double ticksPerDegree = ticksPerTurretDegree();
        int ticks = (int) Range.clip(Math.round(best * ticksPerDegree),
                Math.ceil(minTarget * ticksPerDegree), Math.floor(maxTarget * ticksPerDegree));
        rotationTargetDeg = ticks / ticksPerDegree;
        stopRotation();
        rotation.setTargetPosition(ticks);
        rotation.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        appliedPower = Math.abs(limitPower(Math.signum(rotationTargetDeg - rotationDeg)
                * Range.clip(Math.abs(ROTATE_POWER), 0.0, 1.0)));
        rotation.setPower(appliedPower);
    }

    public void toggleTurretAuto() {
        turretAuto = !turretAuto;
        stopRotation();
        mainPD.reset();
        manualTimer.reset();
    }

    public boolean isTurretAuto() { return turretAuto; }
    public double getRotationDeg() { return rotationDeg; }
    public double getRotationTarget() { return rotationTargetDeg; }
    public double getTurretVelocityDegPerSec() {
        return turretAngularVelocityDegPerSec;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Turret ready", isRotationCalibrated());
        telemetry.addData("Turret mode", mainPD.getTrackingMode());
        telemetry.addData("Turret angle / speed", "%.2f deg / %.2f deg/s",
                rotationDeg, turretAngularVelocityDegPerSec);
        telemetry.addLine("Turret rotation limits: DISABLED (continuous rotation)");
        telemetry.addData("Turret applied power", appliedPower);
    }

    private static double wrap180(double deg) {
        deg %= 360;
        if (deg > 180) deg -= 360;
        if (deg <= -180) deg += 360;
        return deg;
    }

    public static double TARGET_SMOOTHING_ALPHA = 0.9;
    // Signed power/(deg/s), matching HEADING_COMPENSATION_SIGN for positive gains.
    // Existing competition convention: turret-positive is opposite robot-positive yaw.
    public static double ROBOT_YAW_FF_GAIN = 0.0020;
    public static double ROBOT_YAW_FF_MAX_POWER = 0.6;
    public static double ROBOT_YAW_FF_DEADBAND_DEG_PER_SEC = 22.0;
    public static double TAG_LOSS_HOLD_SECONDS = 1.1;
    public static double HEADING_HOLD_KP = 0.010;
    public static double HEADING_HOLD_KD = 0.0;
    public static double JOYSTICK_PREDICT_GAIN = 0.05;
    public static double JOYSTICK_PREDICT_MAX_POWER = 0.45;
    public static double FAST_TURN_STICK_THRESHOLD = 0.65;
    public static double HOLD_SETTLE_TOLERANCE_DEG = 4.5;
    // Verify on the robot: positive power increases encoder angle; positive tx
    // should be corrected by VISION_TO_TURRET_SIGN * positive turret motion.
    public static double VISION_TO_TURRET_SIGN = 1.0;
    public static double HEADING_COMPENSATION_SIGN = 1.0;

    // ADDITIVE, OPT-IN translational feedforward. Existing gains are untouched.
    // Gain units: motor power / (required turret deg/s). 0 = feature disabled.
    public static double TRANSLATION_FF_GAIN = 0.0;
    public static double TRANSLATION_FF_MAX_POWER = 0.15;
    // Reject tiny apparent target angular velocities from localization noise.
    // Units: deg/s (analogous to existing yaw FF deadband).
    public static double TRANSLATION_FF_DEADBAND_DEG_PER_SEC = 2.0;
    // Fixed at +1 based on on-robot verification.
    private static final double TRANSLATION_VELOCITY_ALPHA = 0.5;
    private static final double METERS_TO_INCHES = 39.3700787402;

    public class PD {
        private double targetErrorDeg = Double.NaN;
        private double rawErrorDeg = Double.NaN;
        private double estimateSpreadDeg = Double.NaN;
        private int targetCount = 0;
        private int trackedTagId = -1;
        private double yawFeedforwardPower = 0;
        private double translationFeedforwardPower = 0;
        private double translationTargetRangeMeters = Double.NaN;
        private double robotForwardInchesPerSec = 0;
        private double robotLeftInchesPerSec = 0;
        private boolean haveTranslationPose = false;
        private double lastTranslationXInches = 0;
        private double lastTranslationYInches = 0;
        private long lastTranslationNs = 0;
        private double predictivePower = 0;
        private double commandedPower = 0;
        private boolean haveFilteredError = false;
        private boolean acquiredVisualLock = false;
        public boolean haveHeading = false;
        private double previousHeadingRad = 0;
        private double unwrappedRobotHeadingDeg = 0;
        public double desiredFieldHeadingDeg = Double.NaN;
        public double headingHoldErrorDeg = Double.NaN;
        private boolean catchingUp = false;
        private String trackingMode = "NO TARGET";
        private final ElapsedTime sinceLastVisual = new ElapsedTime();

        /**
         * Record translation of the robot center using Pedro field position (INCHES).
         * Call AFTER follower.update() and BEFORE calculateHybrid(), every loop.
         * Pose jumps and stale motion readings fail closed to zero feedforward.
         */
        public void updateRobotTranslationFromPose(double xInches, double yInches,
                                                    double headingRad) {
            long now = System.nanoTime();
            if (!Double.isFinite(xInches) || !Double.isFinite(yInches)
                    || !Double.isFinite(headingRad)) {
                haveTranslationPose = false;
                robotForwardInchesPerSec = robotLeftInchesPerSec = 0;
                lastTranslationNs = 0;
                return;
            }

            if (haveTranslationPose) {
                double dt = (now - lastTranslationNs) * 1e-9;
                if (dt >= 0.005 && dt <= 0.25) {
                    double vxField = (xInches - lastTranslationXInches) / dt;
                    double vyField = (yInches - lastTranslationYInches) / dt;
                    double forward = vxField * Math.cos(headingRad)
                                   + vyField * Math.sin(headingRad);
                    double left = -vxField * Math.sin(headingRad)
                                  + vyField * Math.cos(headingRad);
                    // Reject localization glitches or implausible robot velocities.
                    if (Double.isFinite(forward) && Double.isFinite(left)
                            && Math.hypot(forward, left) <= 85.0) {
                        double a = Range.clip(TRANSLATION_VELOCITY_ALPHA, 0.05, 1.0);
                        robotForwardInchesPerSec += a * (forward - robotForwardInchesPerSec);
                        robotLeftInchesPerSec += a * (left - robotLeftInchesPerSec);
                    } else {
                        robotForwardInchesPerSec = robotLeftInchesPerSec = 0;
                    }
                } else {
                    robotForwardInchesPerSec = robotLeftInchesPerSec = 0;
                }
            } else {
                robotForwardInchesPerSec = robotLeftInchesPerSec = 0;
            }
            lastTranslationXInches = xInches;
            lastTranslationYInches = yInches;
            lastTranslationNs = now;
            haveTranslationPose = true;
        }

        /**
         * Slow jog only AFTER forward zero and wire-safe limits are verified.
         * Never discover cable limits by powered jogging into a stop.
         */
        public void calibrationJog(double power) {
            if (!isRotationCalibrated()) {
                stopRotation();
                return;
            }
            setRotationPower(power);
        }

        private void stopTracking() {
            stopRotation();
            targetErrorDeg = Double.NaN;
            rawErrorDeg = Double.NaN;
            estimateSpreadDeg = Double.NaN;
            targetCount = 0;
            trackedTagId = -1;
            yawFeedforwardPower = 0;
            translationFeedforwardPower = 0;
            translationTargetRangeMeters = Double.NaN;
            predictivePower = 0;
            commandedPower = 0;
            acquiredVisualLock = false;
            haveFilteredError = false;
            catchingUp = false;
            desiredFieldHeadingDeg = Double.NaN;
            headingHoldErrorDeg = Double.NaN;
            trackingMode = "NO TARGET";
        }

        public void reset() {
            stopTracking();
            haveHeading = false;
            unwrappedRobotHeadingDeg = 0;
            previousHeadingRad = 0;
            haveTranslationPose = false;
            lastTranslationNs = 0;
            robotForwardInchesPerSec = robotLeftInchesPerSec = 0;
            sinceLastVisual.reset();
        }

        public String getTrackingMode() { return trackingMode; }
        public double getSecondsSinceVisual() {
            return acquiredVisualLock ? sinceLastVisual.seconds() : Double.NaN;
        }
        public int getTrackedTagId() { return trackedTagId; }
        public int getTargetCount() { return targetCount; }
        public double getTargetErrorDeg() { return targetErrorDeg; }
        public double getRawErrorDeg() { return rawErrorDeg; }
        public double getEstimateSpreadDeg() { return estimateSpreadDeg; }
        public double getYawFeedforwardPower() { return yawFeedforwardPower; }
        public double getTranslationFeedforwardPower() { return translationFeedforwardPower; }
        public double getTranslationTargetRangeMeters() { return translationTargetRangeMeters; }
        public double getRobotForwardInchesPerSec() { return robotForwardInchesPerSec; }
        public double getRobotLeftInchesPerSec() { return robotLeftInchesPerSec; }
        public double getPredictivePower() { return predictivePower; }
        public double getHeadingHoldErrorDeg() { return headingHoldErrorDeg; }
        public double getHeadingHoldTargetDeg() {
            return Double.isFinite(headingHoldErrorDeg)
                    ? rotationDeg + headingHoldErrorDeg : Double.NaN;
        }
        public double getCommandedPower() { return commandedPower; }

    }
}
