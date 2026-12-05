package org.firstinspires.ftc.teamcode.aim;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import static org.firstinspires.ftc.teamcode.aim.AimConfig.*;

/**
 * Thin wrapper around the goBILDA Pinpoint that gives field-frame position, velocity,
 * (filtered) acceleration and turn rate in inches / radians / seconds.
 *
 * About velocity: you suggested differencing the position between loops. That works, but
 * the Pinpoint already computes velocity internally from its encoders at a much higher rate
 * than our loop, so its getVelX/getVelY/getHeadingVelocity are less noisy. We use those, and
 * difference only the velocity to get acceleration (which IS noisy, so it is low-pass filtered).
 *
 * Your existing Pinpoint setup (pod offsets, encoder directions, resolution) still applies:
 * do it in your OpMode, or paste it into configure() below.
 */
public class PinpointLocalizer {

    public final GoBildaPinpointDriver pinpoint;

    // latest state, field frame
    public double x, y, headingRad;          // in, in, rad
    public double vx, vy, omega;             // in/s, in/s, rad/s
    public double ax, ay, alpha;             // in/s^2, in/s^2, rad/s^2 (filtered)

    private double lastVx, lastVy, lastOmega;
    private long lastNanos = 0;

    public PinpointLocalizer(HardwareMap hw) {
        pinpoint = hw.get(GoBildaPinpointDriver.class, PINPOINT);
    }

    /** Put your team's real Pinpoint setup here (or keep doing it in the OpMode). */
    public void configure() {
        // Same values as Constants.localizerConfig (pedro/Constants.java). Keep the two in sync.
        pinpoint.setOffsets(-0.055012426038426675, -0.029660683917248343, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                                      GoBildaPinpointDriver.EncoderDirection.FORWARD);
    }

    /** Starting pose must be in the SAME field coordinates you use for the goal position. */
    public void setPose(double xIn, double yIn, double headingDeg) {
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, xIn, yIn, AngleUnit.DEGREES, headingDeg));
    }

    /** Call exactly once per loop, before anything that reads the pose. */
    public void update() {
        pinpoint.update();
        Pose2D p = pinpoint.getPosition();
        x = p.getX(DistanceUnit.INCH);
        y = p.getY(DistanceUnit.INCH);
        headingRad = p.getHeading(AngleUnit.RADIANS);

        double rvx = pinpoint.getVelX(DistanceUnit.INCH);
        double rvy = pinpoint.getVelY(DistanceUnit.INCH);
        omega = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);

        if (PINPOINT_VEL_IS_FIELD_FRAME) {
            vx = rvx;
            vy = rvy;
        } else { // rotate robot-frame velocity into the field frame
            double c = Math.cos(headingRad), s = Math.sin(headingRad);
            vx = rvx * c - rvy * s;
            vy = rvx * s + rvy * c;
        }

        long now = System.nanoTime();
        if (lastNanos != 0) {
            double dt = (now - lastNanos) * 1e-9;
            if (dt > 1e-4 && dt < 0.2) {
                double k = ACCEL_FILTER;
                ax    = k * ax    + (1 - k) * (vx - lastVx) / dt;
                ay    = k * ay    + (1 - k) * (vy - lastVy) / dt;
                alpha = k * alpha + (1 - k) * (omega - lastOmega) / dt;
            }
        }
        lastNanos = now;
        lastVx = vx;
        lastVy = vy;
        lastOmega = omega;
    }

    public double speed() {
        return Math.hypot(vx, vy);
    }
}
