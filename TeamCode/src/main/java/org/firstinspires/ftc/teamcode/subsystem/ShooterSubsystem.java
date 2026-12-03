package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;

/**
 * 发射飞轮。
 *
 * <p>默认用电机自带的<b>转速闭环</b>（{@code setVelocity}）：电池电压掉下去也能保持同样的转速，
 * 每一发才打得一样远。这需要接上电机的编码器线；没接的话把
 * {@code Constants.SHOOTER_USE_VELOCITY} 改成 false，改用固定功率（重新 INIT 生效）。
 *
 * <p>所有可调数字都在 {@code Constants} 的 Shooter 一节，可以在 FTC Dashboard 上边转边调转速。
 */
public class ShooterSubsystem implements Subsystem {
    private final DcMotorEx motor;
    private final boolean velocityMode;
    private boolean running;

    public ShooterSubsystem(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, Constants.SHOOTER_NAME);
        motor.setDirection(Constants.SHOOTER_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        // 停的时候让飞轮自己滑停，不硬刹：飞轮很重，急刹伤齿轮。
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        velocityMode = Constants.SHOOTER_USE_VELOCITY;
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(velocityMode
                ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);
    }

    /** 开始转。按住期间每圈都调也没关系，还能让 Dashboard 上改的转速立刻生效。 */
    public void startShooter() {
        running = true;
        if (velocityMode) {
            motor.setVelocity(Constants.SHOOTER_TARGET_RPM * Constants.SHOOTER_TICKS_PER_REV / 60.0);
        } else {
            motor.setPower(Constants.SHOOTER_POWER);
        }
    }

    public void stop() {
        running = false;
        motor.setPower(0);
    }

    public boolean isRunning() {
        return running;
    }

    /** 当前转速（RPM）。没接编码器时恒为 0。 */
    public double getRpm() {
        return motor.getVelocity() * 60.0 / Constants.SHOOTER_TICKS_PER_REV;
    }

    /**
     * 转速到了没有：到了再送球，每一发才打得一样远。
     * 固定功率模式量不到转速，只要在转就算准备好（自己掌握加速时间）。
     */
    public boolean isReady() {
        if (!running) {
            return false;
        }
        if (!velocityMode) {
            return true;
        }
        return Math.abs(getRpm() - Constants.SHOOTER_TARGET_RPM) <= Constants.SHOOTER_READY_TOLERANCE_RPM;
    }
}