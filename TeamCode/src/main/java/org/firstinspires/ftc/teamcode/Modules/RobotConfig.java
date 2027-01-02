package org.firstinspires.ftc.teamcode.Modules;

import com.acmerobotics.dashboard.config.Config;

@Config
public class RobotConfig {
   //Intake Related Variables
    public static double INTAKE_POWER = -1.0;
    public static double SORTER_SERVO_POWER = 1.0;
   //Flower Ramp Related Variables
    public static double FLOWER_SERVO_UP_POSITION = 1.0;
    public static double FLOWER_SERVO_DOWN_POSITION = 0.25;
   //Shooter Related Variables
    public static double POLLEN_GATE_SERVO_CLOSED_POSITION = 0.8;
    public static double POLLEN_GATE_SERVO_OPEN_POSITION = 1.0;
    public static double NECTAR_GATE_SERVO_CLOSED_POSITION = 0.52;
    public static double NECTAR_GATE_SERVO_OPEN_POSITION = 0.33;
    public static double SHOOTER_FULL_POWER_THRESHOLD = 0.96;
    public static double POLLEN_FLYWHEEL_VELOCITY = 1930;
    public static double NECTAR_FLYWHEEL_VELOCITY = -2100;
   //Turret Related Variables
 public static final double FIELD_CENTER_Y = 72.0;
 public static final double HIVE_1_X = 57.5;
 public static final double HIVE_1_Y = 60.5;

 public static final double HIVE_2_X = 57.7;
 public static final double HIVE_2_Y = 85.5;
    public static double TURRET_CENTER_POS = 0.48;
    public static double TURRET_MIN_POS = 0.05;
    public static double TURRET_MAX_POS = 0.95;
    public static double TURRET_GEAR_RATIO= 1.46;
    public static double TURRET_SERVO_RANGE_DEG = 350.0;
    public static double TURRET_OFFSET_X = 0.00;
    public static double TURRET_OFFSET_Y = 0.00;
    //PIDF Related Variables
    public static final double POLLEN_P = 0.00355;
    public static final double POLLEN_I = 0.0;
    public static final double POLLEN_D = 0.0;
    public static final double POLLEN_KS = 0.1867;
    public static final double POLLEN_KV = 0.0004029;
    public static final double NECTAR_P = 0.00355;
    public static final double NECTAR_I = 0.0;
    public static final double NECTAR_D = 0.0;
    public static final double NECTAR_KS = 0.1178;
    public static final double NECTAR_KV = 0.0003969;
}
