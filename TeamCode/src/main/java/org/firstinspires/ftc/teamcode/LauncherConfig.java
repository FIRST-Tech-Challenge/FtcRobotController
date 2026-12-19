package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

/*
 * Launcher + intake values you can change live from FTC Dashboard.
 * Must stay 'public static' (not 'final'). Dashboard changes are lost on restart.
 * Flywheel speeds are in ticks/sec (what setVelocity() and getVelocity() use).
 */
@Config
public class LauncherConfig {
    // Flywheel. Confirmed working values.
    public static double KP = 35.0;
    public static double KI = 0.0;
    public static double KD = 2.5;
    public static double KF = 13.0;

    public static double TARGET_VELOCITY = 1920; // 4 for 4 into the hive, 5 out of 5 runs

    public static double VELOCITY_TOLERANCE = 50;
    public static double REVERSE_POWER = 0.5;

    public static double FEEDER_REST_POS = 0.3;
    public static double FEEDER_FEED_POS = 0.04;

    // Shooting (autos and SimpleShootTest), in seconds
    public static double SPINUP_SECONDS = 5.0;   // flywheel runs this long before the gate opens
    public static double SHOOT_TIME = 4.0;       // gate open + intake + transfer on, long enough for 4 balls
    public static double SCAN_TIME = 8.0;        // autos look for the hive tags this long (flywheel spins meanwhile)
    public static double LONG_SCAN_TIME = 10.0;  // RedScoring and BlueAudience look longer, in case our partner tips the hive

    // Feed motors while shooting
    public static double FLOWER_HOLD_POWER = -0.15;  // constant low reverse power to keep the flower retracted in auto
    public static double FEED_INTAKE_POWER = -0.8;   // flower robot intake, negative pulls in (teleop intakePower)
    public static double TRANSFER_POWER = 0.7;       // carries balls up to the gate (teleop transferPower)

    // LauncherParityTest (opmodes/tests) only
    public static double READY_TIMEOUT = 2.0;

    // StandaloneBlueScoringAuto (opmodes/tests) only
    public static double MIN_SPINUP_TIME = 2.0;      // seconds the flywheel runs before it's allowed to fire
    public static double STEADY_TOLERANCE = 25;      // ticks/sec, tighter than VELOCITY_TOLERANCE (teleop uses 41)
    public static int STEADY_CHECKS = 100;           // loops in a row inside STEADY_TOLERANCE before firing
    public static double STEADY_TIMEOUT = 5.0;       // seconds to wait for a steady flywheel, then fire anyway

    // FlywheelStabilityTest (opmodes/tests) only. No balls, gate stays closed, runs until STOP.
    public static double STABILITY_SAMPLE_MS = 50;
    public static boolean STABILITY_INTAKE_ON = false;   // run the intake during the test (adds load)
    public static boolean STABILITY_TRANSFER_ON = false; // run the transfer during the test (adds load)
    public static double STABILITY_STEADY_AFTER_SECONDS = 10; // steady-state stats only use samples after this
}
