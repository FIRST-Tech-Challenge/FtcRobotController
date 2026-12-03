package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

/*
 * Launcher + intake values you can change live from FTC Dashboard.
 * Must stay 'public static' (not 'final'). Dashboard changes are lost on restart.
 * Flywheel speeds are in ticks/sec (what setVelocity() and getVelocity() use).
 */
@Config
public class LauncherConfig {
    // Flywheel. Matches MainTeleOpBase (Pidf and vel) so autos shoot like teleop.
    public static double KP = 28.0;
    public static double KI = 1.0;
    public static double KD = 0.0;
    public static double KF = 13.0;

    public static double TARGET_VELOCITY = 1860;

    public static double VELOCITY_TOLERANCE = 50;
    public static double REVERSE_POWER = 0.5;

    public static double FEEDER_REST_POS = 0.3;
    public static double FEEDER_FEED_POS = 0.04;

    // seconds
    public static double READY_TIMEOUT = 2.0;
    public static double GATE_OPEN_DELAY = 0.0;  // teleop opens the gate and starts the intake together
    public static double SHOOT_TIME = 4.0;       // gate open + intake on, long enough for 4 balls
    public static double SCAN_TIME = 8.0;
    public static double PARK_TIME = 8.0;

    // Same as MainTeleOpBase while auto-aim is shooting (right trigger held)
    public static double INTAKE_POWER = 0.35;

    // StandaloneBlueScoringAuto (opmodes/tests) only
    public static double MIN_SPINUP_TIME = 2.0;      // seconds the flywheel runs before it's allowed to fire
    public static double STEADY_TOLERANCE = 25;      // ticks/sec, tighter than VELOCITY_TOLERANCE (teleop uses 41)
    public static int STEADY_CHECKS = 100;           // loops in a row inside STEADY_TOLERANCE before firing
    public static double STEADY_TIMEOUT = 5.0;       // seconds to wait for a steady flywheel, then fire anyway
    public static double FEED_INTAKE_POWER = -0.8;   // flower robot intake, negative pulls in (teleop intakePower)
    public static double TRANSFER_POWER = 0.7;       // carries balls up to the gate (teleop transferPower)
}
