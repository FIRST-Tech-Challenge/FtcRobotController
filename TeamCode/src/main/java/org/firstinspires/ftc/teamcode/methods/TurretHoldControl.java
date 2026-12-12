package org.firstinspires.ftc.teamcode.methods;

/** Chassis-relative position feedback shared by TeleOp, calibration and hold tuning. */
public final class TurretHoldControl {
    // New rotation gears, Turret | Hold Auto Tune hold-1307358972: 14/14 validation trials passed twice
    // (moves and shoves), worst 0.06 deg. The old .100/.0015/.120/.25 failed 4/7 and buzzed on these gears.
    // Tolerance raised from the tuned .10 to .30 deg: one encoder tick is .25 deg, so .10 hunted between
    // neighbouring ticks on the robot. .30 lets it rest within one tick (tune: .25 and .50 both passed 7/7).
    public static final Settings DEFAULT = new Settings(.025, .0015, .115, .30);

    private TurretHoldControl() {}

    public static final class Settings {
        public final double kp, kd, minimumPower, toleranceDeg;

        public Settings(double kp, double kd, double minimumPower, double toleranceDeg) {
            if (!Double.isFinite(kp) || kp < 0 || kp > .2
                    || !Double.isFinite(kd) || kd < 0 || kd > .05
                    || !Double.isFinite(minimumPower) || minimumPower < 0 || minimumPower > .4
                    || !Double.isFinite(toleranceDeg) || toleranceDeg < 0 || toleranceDeg > 1.5) {
                throw new IllegalArgumentException("Invalid turret hold settings");
            }
            this.kp = kp;
            this.kd = kd;
            this.minimumPower = minimumPower;
            this.toleranceDeg = toleranceDeg;
        }
    }

    /** Encoder-directed output. Position error never wraps across the mechanical boundary. */
    public static double power(Settings settings, double target, double angle, double velocity, double tolerance) {
        if (!Double.isFinite(target) || !Double.isFinite(angle) || !Double.isFinite(velocity)
                || !Double.isFinite(tolerance) || tolerance < 0 || tolerance > 1.5
                || target < CoordinateTurretControl.MIN_DEG || target > CoordinateTurretControl.MAX_DEG) return 0;
        double error = target - angle;
        if (Math.abs(error) <= tolerance) return 0;
        double power = settings.kp * error - settings.kd * velocity;
        // A minimum drive overcomes friction; never impose it on derivative braking.
        if (power * error > 0 && Math.abs(power) < settings.minimumPower) {
            power = Math.copySign(settings.minimumPower, error);
        }
        return CoordinateTurretControl.limitPower(angle, power);
    }
}
