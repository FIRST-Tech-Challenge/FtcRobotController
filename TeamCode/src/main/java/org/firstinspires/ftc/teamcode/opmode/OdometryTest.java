package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.utils.DashboardField;

/**
 * 标定：里程计死轮方向 / 几何。
 *
 * <p>手推机器人，对照 telemetry 上的原始 pod 读数和融合后的位姿：
 * <ul>
 *   <li>向前推时 forward 增大，向右推时 strafe 增大。</li>
 *   <li>推固定距离核对 X/Y，逆时针转动核对 heading。</li>
 *   <li>原地转动时 X/Y 应基本不变，用于检查两个定位轮的安装偏移。</li>
 * </ul>
 * 按 A 重置位姿到 (0,0,0)。
 */
@TeleOp(name = "Calib: Odometry", group = "Calibration")
public class OdometryTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        Odometry odometry = new Odometry(hardwareMap);
        DashboardField field = new DashboardField();

        telemetry.addLine("手推机器人观察读数。A=重置位姿。开 Dashboard 看位姿: http://192.168.43.1:8080/dash");
        telemetry.update();

        waitForStart();
        odometry.resetPosition();

        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) {
                odometry.resetPosition();
            } else {
                odometry.updatePosition();
            }
            field.draw(odometry); // live pose on the dashboard field

            telemetry.addData("pod forward/strafe (in)", "%.2f / %.2f",
                    odometry.getForwardPodInches(), odometry.getStrafePodInches());
            telemetry.addData("pose", "x %.2f  y %.2f  h %.1f",
                    odometry.getX(), odometry.getY(), odometry.getHeadingDegrees());
            telemetry.addLine("前进时 forward 增大，右移时 strafe 增大，逆时针转时 heading 增大");
            telemetry.update();
        }
    }
}
