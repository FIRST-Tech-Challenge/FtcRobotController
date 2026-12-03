package org.firstinspires.ftc.teamcode.input;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.input.GamepadEx.Button;

/** ★ 全队键位表：改键只改这个文件 ★ */
public final class Controls {

    // ===== 驾驶员（gamepad1）=====
    public static Button INTAKE_IN     = Button.A;        // 按住吸
    public static Button INTAKE_OUT    = Button.B;        // 按住吐
    public static Button SLOW_MODE     = Button.LEFT_BUMPER;   // 按一下切换慢速档
    public static Button RESET_HEADING = Button.OPTIONS;
    public static Button START_SHOOTER = Button.Y;

    // ===== 操作手（gamepad2）=====
    public static Button ARM_UP      = Button.DPAD_UP;    // 按住抬
    public static Button ARM_DOWN    = Button.DPAD_DOWN;  // 按住放
    public static Button CLAW_TOGGLE = Button.X;          // 按一下开 / 关

    public static double SLOW_SCALE = 0.66;               // 慢速档约 40% 功率

    // ===== 下面一般不用改 =====
    private final GamepadEx driver;
    private final GamepadEx operator;
    private boolean slow;

    public Controls(Gamepad gamepad1, Gamepad gamepad2) {
        driver = new GamepadEx(gamepad1);
        operator = new GamepadEx(gamepad2);
    }

    /** 每圈循环开头调用一次，而且只调一次。 */
    public void update() {
        driver.readButtons();
        operator.readButtons();
        if (driver.wasJustPressed(SLOW_MODE)) slow = !slow;
    }

    // 底盘
    private double scale()  { return slow ? SLOW_SCALE : 1.0; }
    public double forward() { return -driver.leftStickY() * scale(); }   // 摇杆上推是负数
    public double strafe()  { return driver.leftStickX() * scale(); }
    public double turn()    { return -driver.rightStickX() * scale(); }  // 逆时针为正
    public boolean resetHeading() { return driver.wasJustPressed(RESET_HEADING); }

    // 进料：按住
    public boolean intakeIn()  { return driver.isDown(INTAKE_IN); }
    public boolean intakeOut() { return driver.isDown(INTAKE_OUT); }

    // 手臂：按住
    public boolean armUp()   { return operator.isDown(ARM_UP); }
    public boolean armDown() { return operator.isDown(ARM_DOWN); }

    //NOTE Shooter
    public boolean shooter() { return operator.isDown(START_SHOOTER); }

    // 爪子：按一下切换
    public boolean clawToggle() { return operator.wasJustPressed(CLAW_TOGGLE); }
}