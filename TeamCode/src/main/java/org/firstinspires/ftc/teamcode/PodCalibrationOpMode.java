package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.RobotConstants;
import org.firstinspires.ftc.teamcode.utils.DButton;

import java.util.Arrays;
import java.util.Locale;
import java.util.UUID;

/**
 * Three-pod odometry calibration on the Driver Hub, without the Pedro AutoTune web page.
 * Gamepad 1. Drive motors stay unpowered (float); you push the robot by hand.
 *
 *   A ............ start when idle, cancel the active measurement when measuring
 *   X ............ save FORWARD: push the robot straight forward exactly D inches first
 *   Y ............ save STRAFE: push the robot to its left exactly D inches first
 *   B ............ save TURN: rotate the robot N full turns counterclockwise in place first
 *   R3 ........... save the complete X/Y/B set and open the next set
 *   LB + RB ...... reject the current set while idle
 *   D-pad up/down  D +/- 6 inches (default 48)      D-pad left/right  N -/+ 1 turn (default 1)
 *
 * Counts are raw encoder ticks, the same thing Pedro's localizer reads before its direction
 * multiplier, so the directions and numbers shown can be copied into pedro/Constants.java.
 * Every saved step and every completed set is written to the robot log under the tag "PodCal".
 */
@TeleOp(name = "Pod Calibration (no web page)", group = "Diagnostics")
public class PodCalibrationOpMode extends OpMode {
    private static final String TAG = "PodCal";

    // Pod encoder ports, by the motor name whose encoder socket the pod plugs into.
    private static final String LEFT = RobotConstants.EncoderWheel.LEFT;
    private static final String RIGHT = RobotConstants.EncoderWheel.RIGHT;
    private static final String STRAFE = RobotConstants.EncoderWheel.CENTER;
    private static final String[] DRIVE = {RobotConstants.Wheel.FRONT_LEFT, RobotConstants.Wheel.FRONT_RIGHT,
            RobotConstants.Wheel.BACK_LEFT, RobotConstants.Wheel.BACK_RIGHT};

    private DcMotorEx left;
    private DcMotorEx right;
    private DcMotorEx strafe;
    private final long[] zero = new long[3];

    private final DButton measureButton = new DButton();
    private final DButton forwardButton = new DButton();
    private final DButton strafeButton = new DButton();
    private final DButton turnButton = new DButton();
    private final DButton saveSetButton = new DButton();
    private final DButton rejectButton = new DButton();
    private final DButton distanceUp = new DButton();
    private final DButton distanceDown = new DButton();
    private final DButton turnsUp = new DButton();
    private final DButton turnsDown = new DButton();

    private double distance = 48.0;
    private int turns = 1;
    private final String sessionId = UUID.randomUUID().toString();
    private int setNumber = 1;
    private Calibration cal = new Calibration();
    private boolean measuring;
    private String notice = "Press START to begin.";

    @Override
    public void start() {
        notice = "Set D/N, then press A.";
    }

    @Override
    public void init() {
        HardwareMap map = hardwareMap;
        for (String name : DRIVE) {
            DcMotor motor = map.tryGet(DcMotor.class, name);
            if (motor != null) {
                motor.setPower(0);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            }
        }
        left = map.tryGet(DcMotorEx.class, LEFT);
        right = map.tryGet(DcMotorEx.class, RIGHT);
        strafe = map.tryGet(DcMotorEx.class, STRAFE);
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        zeroCounts();
    }

    @Override
    public void init_loop() {
        showScreen();
    }

    @Override
    public void loop() {
        Gamepad g = gamepad1;
        measureButton.update(g.a);
        forwardButton.update(g.x);
        strafeButton.update(g.y);
        turnButton.update(g.b);
        saveSetButton.update(g.right_stick_button);
        rejectButton.update(g.left_bumper && g.right_bumper);
        distanceUp.update(g.dpad_up);
        distanceDown.update(g.dpad_down);
        turnsUp.update(g.dpad_right);
        turnsDown.update(g.dpad_left);

        if (!measuring) {
            if (distanceUp.pressed()) distance += 6;
            if (distanceDown.pressed()) distance = Math.max(6, distance - 6);
            if (turnsUp.pressed()) turns = Math.min(5, turns + 1);
            if (turnsDown.pressed()) turns = Math.max(1, turns - 1);
        }

        if (measureButton.pressed()) {
            zeroCounts();
            measuring = !measuring;
            notice = measuring ? "Counts zeroed." : "Canceled. Saved steps kept.";
        } else if (!measuring && saveSetButton.pressed()) {
            saveCompleteSet();
        } else if (!measuring && rejectButton.pressed()) {
            rejectSavedSet();
        } else if (forwardButton.pressed() || strafeButton.pressed() || turnButton.pressed()) {
            if (measuring) {
                long[] d = counts();
                SaveResult result;
                if (forwardButton.pressed()) {
                    result = cal.saveForward(d[0], d[1], d[2], distance);
                } else if (strafeButton.pressed()) {
                    result = cal.saveStrafe(d[0], d[1], d[2], distance);
                } else {
                    result = cal.saveTurn(d[0], d[1], d[2], turns);
                }
                notice = result.notice;
                if (result.saved) {
                    measuring = false;
                    zeroCounts();
                }
                RobotLog.ii(TAG, "%s | %s", result.log, cal.summary().replace('\n', ' '));
            } else {
                notice = "Press A before measuring.";
            }
        }
        showScreen();
    }

    private void saveCompleteSet() {
        if (!cal.isComplete()) {
            notice = "Need X, Y and B to save.";
            return;
        }
        RobotLog.ii(TAG, "SET SAVED: session=%s set=%d %s | %s", sessionId, setNumber,
                cal.countRecord(), cal.summary().replace('\n', ' '));
        notice = "Set " + setNumber + " saved.";
        setNumber++;
        clearCurrentSet();
    }

    private void rejectSavedSet() {
        if (cal.forwardCounts == null && cal.strafeCounts == null && cal.turnCounts == null) {
            notice = "No saved measurements.";
            return;
        }
        RobotLog.ii(TAG, "SET REJECTED: session=%s set=%d %s", sessionId, setNumber, cal.countRecord());
        clearCurrentSet();
        notice = "Current set rejected.";
    }

    private void clearCurrentSet() {
        cal = new Calibration();
        zeroCounts();
    }

    @Override
    public void stop() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.CLASSIC);
    }

    private void showScreen() {
        String podStatus = String.format(Locale.ROOT, "Pods   L:%s R:%s S:%s",
                left == null ? "--" : "OK", right == null ? "--" : "OK", strafe == null ? "--" : "OK");
        String[] rows = screenRows(cal, counts(), distance, turns, setNumber, measuring, podStatus, notice);
        for (int i = 0; i < rows.length; i++) {
            telemetry.addLine(displayRow(rows[i], i == 0 && measuring));
        }
        telemetry.update();
    }

    // Every state uses the same rows. Empty measurements occupy the numeric columns from INIT.
    static String[] screenRows(Calibration cal, long[] d, double distance, int turns, int setNumber,
                               boolean measuring, String podStatus, String notice) {
        boolean forwardSaved = cal.forwardCounts != null;
        boolean strafeSaved = cal.strafeCounts != null;
        boolean complete = cal.isComplete();
        String imbalance = forwardSaved ? String.format(Locale.ROOT, "%+.1f%%",
                100 * (cal.leftTicksPerInch - cal.rightTicksPerInch)
                        / ((cal.leftTicksPerInch + cal.rightTicksPerInch) / 2)) : "--";
        String next;
        if (measuring) {
            next = "X fwd / Y left / B CCW";
        } else if (complete) {
            next = "R3 save set / A redo a step";
        } else {
            next = "A start / X fwd / Y left / B CCW";
        }

        String finish = "Done? STOP, then post 'pull'.";
        if (measuring) {
            finish = "A cancel active measurement";
        } else if (complete) {
            finish = "R3 = right-stick click";
        }

        return new String[]{
                "SET " + field(Integer.toString(setNumber), 3)
                        + (measuring ? "  >> MEASURING <<" : "  READY  LB+RB reject"),
                (measuring ? "Locked D" : "D-pad  D") + field(String.format(Locale.ROOT, "%.0f", distance), 4)
                        + "in U/D  N " + turns + " L/R",
                "Now   " + tickColumns(d, 0, 1, 2),
                "X " + (forwardSaved ? "OK " : "-- ") + tickColumns(cal.forwardCounts, 0, 1),
                "Y " + (strafeSaved ? "OK " : "-- ") + tickColumns(cal.strafeCounts, 2),
                "B " + (cal.turnCounts != null ? "OK " : "-- ") + tickColumns(cal.turnCounts, 0, 1, 2),
                "FwdIn " + decimalField(cal.forwardTicksToInches(), "%.7f", 9) + " L/R " + field(imbalance, 7),
                "Dir L " + field(forwardSaved ? Calibration.direction(cal.leftDirection) : "--", 7)
                        + " R " + field(forwardSaved ? Calibration.direction(cal.rightDirection) : "--", 7),
                "StrIn " + decimalField(cal.strafeTicksToInches(), "%.7f", 9)
                        + " S " + field(strafeSaved ? Calibration.direction(cal.strafeDirection) : "--", 7),
                "Pod Y L " + decimalField(cal.leftPodY, "%+.2f", 7)
                        + " R " + decimalField(cal.rightPodY, "%+.2f", 7) + " in",
                "Str X " + decimalField(cal.strafePodX, "%+.2f", 7) + " in  Turn=Fwd",
                podStatus,
                notice,
                next,
                finish,
        };
    }

    private static final String POD_LABELS = "LRS";

    private static String tickColumns(long[] counts, int... indices) {
        StringBuilder result = new StringBuilder();
        for (int index : indices) {
            if (result.length() > 0) {
                result.append(' ');
            }
            String value = counts == null ? "--" : String.format(Locale.ROOT, "%+d", counts[index]);
            result.append(POD_LABELS.charAt(index)).append(field(value, 7));
        }
        return result.toString();
    }

    private static String decimalField(double value, String pattern, int width) {
        return field(Double.isNaN(value) ? "--" : String.format(Locale.ROOT, pattern, value), width);
    }

    private static String field(String value, int width) {
        String bounded = value.length() <= width ? value : "OVR";
        return String.format(Locale.ROOT, "%" + width + "s", bounded);
    }

    static String displayRow(String value, boolean emphasized) {
        String row = String.format(Locale.ROOT, "%-32s", value);
        String html = "<tt>" + row.replace("&", "&amp;").replace("<", "&lt;")
                .replace(">", "&gt;").replace(" ", "&nbsp;") + "</tt>";
        return emphasized ? "<font color=\"#FFD166\">" + html + "</font>" : html;
    }


    private void zeroCounts() {
        zero[0] = raw(left);
        zero[1] = raw(right);
        zero[2] = raw(strafe);
    }

    private long[] counts() {
        return new long[]{raw(left) - zero[0], raw(right) - zero[1], raw(strafe) - zero[2]};
    }

    /** Raw encoder ticks: getCurrentPosition() undone of the motor's own direction, as Pedro's Encoder does. */
    private static long raw(DcMotorEx motor) {
        if (motor == null) {
            return 0;
        }
        int position = motor.getCurrentPosition();
        return motor.getDirection() == DcMotorSimple.Direction.REVERSE ? -position : position;
    }

    static final class SaveResult {
        final boolean saved;
        final String notice;
        final String log;

        SaveResult(boolean saved, String notice, String log) {
            this.saved = saved;
            this.notice = notice;
            this.log = log;
        }
    }

    /** The math, kept free of hardware so it can be unit tested. */
    static final class Calibration {
        // Forward step
        double leftTicksPerInch = Double.NaN;
        double rightTicksPerInch = Double.NaN;
        double leftDirection = 1;
        double rightDirection = 1;
        double strafeCrossDuringForward = Double.NaN;
        // Strafe step
        double strafeTicksPerInch = Double.NaN;
        double strafeDirection = 1;
        double forwardCrossDuringStrafe = Double.NaN;
        // Raw counts each step saved (null until done), for the checklist lines.
        long[] forwardCounts;
        long[] strafeCounts;
        long[] turnCounts;
        double forwardInchesSaved = Double.NaN;
        double strafeInchesSaved = Double.NaN;
        int turnsSaved;
        // Turn step
        double leftPodY = Double.NaN;
        double rightPodY = Double.NaN;
        double strafePodX = Double.NaN;

        SaveResult saveForward(long l, long r, long s, double inches) {
            if (l == 0 || r == 0) {
                return new SaveResult(false, "Forward: a pod read zero.",
                        "FORWARD not saved: a pod read 0 (L " + l + ", R " + r + "). Check that pod.");
            }
            forwardCounts = new long[]{l, r, s};
            forwardInchesSaved = inches;
            leftDirection = Math.signum(l);
            rightDirection = Math.signum(r);
            leftTicksPerInch = Math.abs(l) / inches;
            rightTicksPerInch = Math.abs(r) / inches;
            strafeCrossDuringForward = s / ((Math.abs(l) + Math.abs(r)) / 2.0);
            computeOffsets();
            return new SaveResult(true, "Forward saved.",
                    String.format(Locale.ROOT, "FORWARD saved: L %d R %d ticks over %.0f in", l, r, inches));
        }

        SaveResult saveStrafe(long l, long r, long s, double inches) {
            if (s == 0) {
                return new SaveResult(false, "Strafe pod read zero.",
                        "STRAFE not saved: strafe pod read 0. Check the pod and its cable.");
            }
            strafeCounts = new long[]{l, r, s};
            strafeInchesSaved = inches;
            strafeDirection = Math.signum(s);
            strafeTicksPerInch = Math.abs(s) / inches;
            forwardCrossDuringStrafe = ((l + r) / 2.0) / Math.abs(s);
            computeOffsets();
            return new SaveResult(true, "Strafe saved.",
                    String.format(Locale.ROOT, "STRAFE saved: S %d (L %d R %d) ticks over %.0f in", s, l, r, inches));
        }

        /** Any order: the turn is kept and the offsets are worked out once forward and strafe exist too. */
        SaveResult saveTurn(long l, long r, long s, int turnCount) {
            if (l == 0 && r == 0 && s == 0) {
                return new SaveResult(false, "Turn: no pod moved.",
                        "TURN not saved: no pod moved. Spin the robot, then press B.");
            }
            turnCounts = new long[]{l, r, s};
            turnsSaved = turnCount;
            computeOffsets();
            boolean waitingForPushes = Double.isNaN(strafePodX);
            return new SaveResult(true, waitingForPushes ? "Turn saved; needs X and Y." : "Turn saved.",
                    String.format(Locale.ROOT, "TURN saved: L %d R %d S %d ticks over %d turn%s%s", l, r, s,
                            turnCount, turnCount == 1 ? "" : "s", waitingForPushes ? " (offsets after X and Y)" : ""));
        }

        boolean isComplete() {
            return forwardCounts != null && strafeCounts != null && turnCounts != null;
        }

        String countRecord() {
            return String.format(Locale.ROOT, "X=%s X_in=%.0f Y=%s Y_in=%.0f B=%s N=%d",
                    Arrays.toString(forwardCounts), forwardInchesSaved,
                    Arrays.toString(strafeCounts), strafeInchesSaved, Arrays.toString(turnCounts), turnsSaved);
        }

        /** A counterclockwise turn moves a forward pod at y by -y*theta and the strafe pod at x by x*theta. */
        void computeOffsets() {
            if (turnCounts == null || Double.isNaN(forwardTicksToInches()) || Double.isNaN(strafeTicksToInches())) {
                return;
            }
            double theta = 2 * Math.PI * turnsSaved; // counterclockwise is positive
            leftPodY = -(turnCounts[0] * leftDirection) * forwardTicksToInches() / theta;
            rightPodY = -(turnCounts[1] * rightDirection) * forwardTicksToInches() / theta;
            strafePodX = (turnCounts[2] * strafeDirection) * strafeTicksToInches() / theta;
        }

        double forwardTicksToInches() {
            if (Double.isNaN(leftTicksPerInch) || Double.isNaN(rightTicksPerInch)) {
                return Double.NaN;
            }
            return 2.0 / (leftTicksPerInch + rightTicksPerInch);
        }

        double strafeTicksToInches() {
            return Double.isNaN(strafeTicksPerInch) ? Double.NaN : 1.0 / strafeTicksPerInch;
        }

        static String direction(double sign) {
            return sign < 0 ? "REVERSE" : "FORWARD";
        }

        /** Result lines "Key: value" for the screen and the log. */
        String summary() {
            StringBuilder b = new StringBuilder();
            if (!Double.isNaN(forwardTicksToInches())) {
                b.append(String.format(Locale.ROOT, "fwdIn %.7f  L/R %+.1f%%%n", forwardTicksToInches(),
                        100 * (leftTicksPerInch - rightTicksPerInch) / ((leftTicksPerInch + rightTicksPerInch) / 2)));
                b.append(String.format(Locale.ROOT, "dir L %s  R %s%n", direction(leftDirection), direction(rightDirection)));
            }
            if (!Double.isNaN(strafeTicksToInches())) {
                b.append(String.format(Locale.ROOT, "strIn %.7f  S %s%n", strafeTicksToInches(), direction(strafeDirection)));
            }
            if (!Double.isNaN(strafePodX)) {
                b.append(String.format(Locale.ROOT, "podY L %+.2f R %+.2f in%n", leftPodY, rightPodY));
                b.append(String.format(Locale.ROOT, "strafeX %+.2f in  turn = fwdIn%n", strafePodX));
            }
            return b.toString();
        }
    }
}
