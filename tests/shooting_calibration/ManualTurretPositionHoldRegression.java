package org.firstinspires.ftc.teamcode.methods;

public final class ManualTurretPositionHoldRegression {
    private static void check(boolean value, String message) {
        if (!value) throw new AssertionError(message);
    }

    public static void main(String[] args) {
        ManualTurretPositionHold hold = new ManualTurretPositionHold();
        hold.reset(0);
        check(hold.update(0, 0, true) == 0, "Startup holds forward without moving");
        double correction = hold.update(10, 0, true);
        check(correction < 0, "Driving disturbance commands motion back to the stored angle");
        check(hold.targetDeg() == 0, "Disturbances never redefine the target");
        check(CoordinateTurretControl.motorPower(10, correction, -1) > 0,
                "Use the calibration OpMode's measured motor sign");
        check(hold.update(10, .25, true) == .25, "Manual jog overrides holding");
        hold.update(30, .25, true);
        check(hold.update(34, 0, true) == 0, "Latch position on release rather than before the final jog");
        check(hold.targetDeg() == 34, "Hold the newly chosen manual angle");
        check(hold.update(40, 0, true) < 0, "Hold release angle through later disturbances");
        check(hold.update(28, 0, true) > 0, "Correct disturbances in both directions");
        hold.reset(0);
        check(hold.update(.29, 0, true) == 0, "No correction inside 0.30 degrees");
        check(hold.update(.30, 0, true) == 0, "No correction at the positive tolerance boundary");
        check(hold.update(-.30, 0, true) == 0, "No correction at the negative tolerance boundary");
        check(hold.update(.31, 0, true) < 0, "Correct immediately above positive tolerance");
        check(hold.update(-.31, 0, true) > 0, "Correct immediately below negative tolerance");
        check(CoordinateTurretControl.calculate(0, .26, 1).power == 0,
                "Shared coordinate aiming keeps its existing tolerance");
        check(!CoordinateTurretControl.calculate(0, 1, 1, 0, Double.NaN).reachable,
                "Reject invalid custom tolerance");
        check(!CoordinateTurretControl.calculate(0, 1, 1, 0, -.25).reachable,
                "Reject negative custom tolerance");

        hold.reset(-179);
        check(hold.update(179, 0, true) == -CoordinateTurretControl.MAX_POWER,
                "Never wrap the position error across the mechanical rear boundary");
        hold.reset(180);
        check(hold.update(170, 0, true) > 0, "Preserve the positive rear endpoint");
        check(hold.update(180, .25, true) == 0, "Block outward manual power at upper limit");
        check(hold.update(-180, -.25, true) == 0, "Block outward manual power at lower limit");
        check(hold.update(-180, .25, true) > 0, "Permit manual recovery inward from a limit");
        hold.reset(190);
        check(hold.update(190, 0, true) == 0, "Do not wrap an out-of-range target");

        hold.reset(0);
        check(hold.update(20, 0, false) == 0, "Sensor/mode fault disables holding");
        check(hold.update(25, 0, true) == 0, "Recovery captures current angle without a stale-target jump");
        check(hold.targetDeg() == 25, "Recovered target is current angle");
        check(hold.update(Double.NaN, 0, true) == 0, "Invalid angle disables holding");
        check(hold.update(20, Double.NaN, true) == 0, "Invalid command disables holding");

        ManualTurretPositionHold adjustable = new ManualTurretPositionHold();
        adjustable.reset(0);
        check(adjustable.toleranceDeg() == .30, "Start each instance at 0.30 degrees");
        adjustable.primeToleranceButtons(true, false);
        adjustable.updateToleranceButtons(true, false);
        check(adjustable.toleranceDeg() == .30, "Ignore a bumper held through START");
        adjustable.updateToleranceButtons(false, false);
        adjustable.updateToleranceButtons(true, false);
        check(adjustable.toleranceDeg() == .25, "One decrease tap changes exactly 0.05 degrees");
        check(adjustable.update(.28, 0, true) < 0, "New tolerance affects feedback immediately");
        adjustable.updateToleranceButtons(true, false);
        check(adjustable.toleranceDeg() == .25, "Held bumper does not repeat");
        adjustable.updateToleranceButtons(false, false);
        adjustable.updateToleranceButtons(false, true);
        check(adjustable.toleranceDeg() == .30, "Increase reverses one decrease without drift");
        check(adjustable.update(.28, 0, true) == 0, "Increasing tolerance stops correction inside the new band");
        check(adjustable.targetDeg() == 0, "Tolerance adjustment preserves the hold target");
        adjustable.updateToleranceButtons(false, false);
        adjustable.updateToleranceButtons(true, true);
        check(adjustable.toleranceDeg() == .30, "Opposing buttons make no change");
        for (int i = 0; i < 40; i++) {
            adjustable.updateToleranceButtons(false, false);
            adjustable.updateToleranceButtons(true, false);
        }
        check(adjustable.toleranceDeg() == 0, "Lower bound is zero");
        for (int i = 0; i < 40; i++) {
            adjustable.updateToleranceButtons(false, false);
            adjustable.updateToleranceButtons(false, true);
        }
        check(adjustable.toleranceDeg() == 1.5, "Upper bound is the previous 1.5-degree tolerance");
        System.out.println("Manual turret position hold regressions passed");
    }
}
