package org.firstinspires.ftc.teamcode.utils;

import com.acmerobotics.dashboard.config.Config;

/**
 * FTC Robot Constants — single source of truth for all tuning.
 *
 * <p>Annotated with {@code @Config}, so every {@code public static} field below can also be
 * tuned LIVE from FTC Dashboard (http://192.168.43.1:8080/dash) without re-deploying.
 *
 * <p>★★★ 上机前必调清单 (MUST-TUNE BEFORE DRIVING) ★★★
 * 下面用 [必调] 标出的项目，不改对机器人就跑不正常。完整说明见 ROBOT_GUIDE.md。
 * <ol>
 *   <li>[必调] 驱动电机方向 FL/FR/RL/RR_REVERSED —— 先确认四个轮子都"正功率前进"。</li>
 *   <li>[必调] 里程计 ODO_FORWARD_Y_OFFSET / ODO_STRAFE_X_OFFSET —— 用尺子实测，决定定位精度。</li>
 *   <li>[必调] 里程计 pod 方向 ODO_*_REVERSED + 线数/轮径 ODO_TICKS/DIAMETER。</li>
 *   <li>[必调] IMU 安装方向 IMU_LOGO_DIRECTION / IMU_USB_DIRECTION。</li>
 *   <li>[必调] 设备名 *_NAME —— 必须和 Robot Controller 配置里的名字完全一致。</li>
 *   <li>[调优] 距离/平移/航向 PID、到位容差、死区/曲线、加速度限制。</li>
 * </ol>
 * 每一项在下方都有 [必调]/[调优] 标记。
 */
@Config
public final class Constants {




    // 防止被实例化 (Prevent instantiation)
    private Constants() {}



    // ========== Shooter ==============
    // 所有shooter 需要的参数 详细见subsystem/ShooterSubsystem.java
    public static final int SHOOTER_TICKS_PER_REV = 1;
    public static int SHOOTER_TARGET_RPM = 1000;
    public static final String SHOOTER_NAME = "ShooterMotor"; //TODO 记得改
    public static final boolean SHOOTER_REVERSED = false;
    public static final boolean SHOOTER_USE_VELOCITY = true;
    public static final double SHOOTER_READY_TOLERANCE_RPM = 50; //Note 如果现在和目标转速的差小于这个数就代表准备完成
    public static final double SHOOTER_POWER = 0.8; //note 用不着 因为Shooter_use_velocity = ture
    // ========== PID Control ==========
    // [调优] 单编码器距离控制 PID（MoveDistance）
    // 调法: 先只加 KP 到刚开始震荡, 再加 KD 压震荡, 最后视稳态误差加一点 KI。
    public static double DRIVE_KP = 0.8;        // Proportional gain (largerz = faster response)
    public static double DRIVE_KI = 0.0;        // Integral gain (corrects steady-state error)
    public static double DRIVE_KD = 0.1;        // Derivative gain (dampens oscillation)

    // [调优] 位姿控制必须把“英寸”和“角度”分开调，不能共用一套增益。
    // Defaults intentionally preserve the old shared controller behavior; tune each group on-robot.
    public static double TRANSLATION_KP = 0.8;   //TODO MoveToPosition X/Y (inches)
    public static double TRANSLATION_KI = 0.0;
    public static double TRANSLATION_KD = 0.1;
    public static double HEADING_KP = 0.8;       //TODO MoveToPosition heading (degrees)
    public static double HEADING_KI = 0.0;
    public static double HEADING_KD = 0.1;

    // PID计算的输出限制（防止积分饱和）
    // Output limits prevent motor commands from exceeding [-1.0, 1.0]
    public static double PID_MIN_OUTPUT = -1.0; //TODO
    public static double PID_MAX_OUTPUT = 1.0;  //TODO
    public static double PID_MIN_INTEGRAL = -1.0;   //TODO
    public static double PID_MAX_INTEGRAL = 1.0;    //TODO

    // ========== Position Control Tolerances (到位判据) ==========
    // [调优] 自动到位的容差与稳定时间。太松会差很远就算到位，太紧可能永远到不了。
    public static double POSITION_TOLERANCE = 0.5;   //TODO X/Y 到位容差 (inch), 用于 MoveToPosition
    public static double HEADING_TOLERANCE = 2.0;    // 航向到位容差 (deg), 用于 MoveToPosition
    public static double DISTANCE_TOLERANCE = 0.1;   // 直线距离容差 (inch), 用于 MoveDistance
    // 必须在容差内连续保持这么久才算"到位", 防止终点附近来回抖动。
    public static long POSITION_SETTLING_MS = 150;

    // ========== Odometry (里程计) ==========
    // [必调] 两个定位轮相对旋转中心的偏移，单位 inch。以下是旧安装位置的估值。
    public static double ODO_FORWARD_Y_OFFSET = -7.1; // 前后轮横向偏移，右为正
    public static double ODO_STRAFE_X_OFFSET = -6.5;  // 横移轮前后偏移，前为正
    public static double ROBOT_RADIUS = 7.1;         // 机器人半径 (inch)

    // [必调] 定位轮插入的 REV Hub 电机编码器口，在 Robot Controller 中的设备名
    public static String ODO_FORWARD_NAME = "odoLeft";
    public static String ODO_STRAFE_NAME = "odoBack";

    // [必调] 前进时 forward 增大，向右平移时 strafe 增大
    public static boolean ODO_FORWARD_REVERSED = false;
    public static boolean ODO_STRAFE_REVERSED = false;

    // ========== Encoder (编码器) ==========
    // [校准] 驱动电机编码器参数 (用于 MoveDistance)。按你的电机规格改。
    public static double TICKS_PER_REVOLUTION = 537.7;  //TODO REV HD Hex电机规格
    public static double WHEEL_DIAMETER = 3.77953;      // 驱动轮直径 (inch)

    // goBILDA 4-Bar 默认 32 mm、2000 ticks/rev。48 mm Swingarm 只需修改轮径。
    public static double ODO_TICKS_PER_REVOLUTION = 2000.0;
    public static double ODO_WHEEL_DIAMETER = 32.0 / 25.4; // inch

    // ========== Input Processor (输入处理) ==========
    // [调优] 手柄死区和输入曲线，按驾驶员手感调。
    public static double DEADZONE = 0.08;        //TODO 摇杆死区（低于此值认为0）
    public static double CURVE_POWER = 4.0;      //TODO 输入曲线幂次（>1 低速更细腻）

    // ========== Motor Control (电机控制) ==========
    // 电机功率范围
    public static double MAX_MOTOR_POWER = 1.0;
    public static double MIN_MOTOR_POWER = -1.0;

    // [必调] 驱动电机设备名 (必须和 Robot Controller 配置里的名字完全一致)
    public static String FL_NAME = "FL";    //TODO
    public static String FR_NAME = "FR";    //TODO
    public static String RL_NAME = "RL";    //TODO
    public static String RR_NAME = "RR";    //TODO

    // [必调] 驱动电机方向：跑 MecanumTeleOp 时确认每个轮子"正摇杆=前进"，不对就翻这里。
    public static boolean FL_REVERSED = true; //TODO
    public static boolean FR_REVERSED = false;  //TODO
    public static boolean RL_REVERSED = false;   //TODO
    public static boolean RR_REVERSED = true;  //TODO

    // ========== Movement Timing (移动时序) ==========
    public static long UPDATE_INTERVAL_MS = 10;    // 每个控制周期10毫秒 (参考值)
    // [调优] 每秒允许的最大功率变化量；按真实 dt 计算，不受循环频率影响。
    // 5.0 表示约 0.2 秒从 0 爬到满功率。
    public static double MAX_ACCELERATION = 5.0;
    public static boolean DRIVE_SLEW_ENABLED = true;  // 仅 TeleOp 路径使用；自动 raw drive 不受影响

    // ========== Robot Dimensions (机器人尺寸) ==========
    // 根据实际机器人更新这些值
    public static double ROBOT_LENGTH = 18.0;      //TODO 机器人长度 (inch)
    public static double ROBOT_WIDTH = 16.5;       // 机器人宽度 (inch)

    // ========== Potentiometer (电位器) ==========
    // 线性电位器参数，用于测量物理伸展距离
    public static double POTENTIOMETER_MAX_DISTANCE = 24.0;    //TODO 最大伸展距离 (inch)
    public static double POTENTIOMETER_DEFAULT_OFFSET = 0.0;   // 默认零点偏移 (inch)

    // ========== IMU (惯性测量单元) ==========
    // Control/Expansion Hub 内置 IMU，朝向决定 yaw 的正方向。
    // [必调] 按 Hub 在机器人上的实际安装方向改下面两个字符串，否则场地相对驾驶/航向全错。
    // 取值见 RevHubOrientationOnRobot 枚举: UP/DOWN/LEFT/RIGHT/FORWARD/BACKWARD。
    public static String IMU_NAME = "imu";                 //TODO [必调] 与配置里的 IMU 名一致
    public static String IMU_LOGO_DIRECTION = "UP";       //TODO Hub 上 REV logo 朝向
    public static String IMU_USB_DIRECTION = "FORWARD";   //TODO Hub 上 USB 口朝向

    // ========== Camera (摄像头安装位置) ==========
    // Project frame: X forward, Y right, Z upward. Convert explicitly at vision APIs that use
    // the FTC right-handed (+Y left) frame. Distances are inches; angles are degrees.
    public static double CAMERA_X_OFFSET = 0.0;     //TODO 记得改
    public static double CAMERA_Y_OFFSET = 0.0;
    public static double CAMERA_Z_OFFSET = 0.0;
    public static double CAMERA_YAW = 0.0;
    public static double CAMERA_PITCH = 0.0;
    public static double CAMERA_ROLL = 0.0;
    public static long CAMERA_FRAME_INTERVAL_MS = 0;

    /** Converts drive-motor encoder ticks to inches using live wheel settings. */
    public static double ticksToInches(double ticks) {
        return ticks * Math.PI * WHEEL_DIAMETER / TICKS_PER_REVOLUTION;
    }

    /** Converts odometry dead-wheel encoder ticks to inches using live pod settings. */
    public static double odoTicksToInches(double ticks) {
        return ticks * odoInchesPerTick();
    }

    /** Inches travelled per odometry tick. */
    public static double odoInchesPerTick() {
        return Math.PI * ODO_WHEEL_DIAMETER / ODO_TICKS_PER_REVOLUTION;
    }
}
