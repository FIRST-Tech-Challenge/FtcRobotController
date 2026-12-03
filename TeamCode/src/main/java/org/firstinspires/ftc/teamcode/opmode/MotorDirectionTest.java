package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.DriveHardware;
import org.firstinspires.ftc.teamcode.utils.LoopDiagnostics;

/**
 * 标定：驱动电机方向 / 名称映射。
 *
 * <p>一次只转一个驱动电机（按住对应键），观察对应的轮子。该轮应当"向前"转。
 * 如果某个轮子反了，去 Constants 翻它的 {@code *_REVERSED}；如果按了某键却是别的轮子在转，
 * 说明设备名接反了，去 Robot Controller 配置或 Constants 的 {@code *_NAME} 修正。
 *
 * <p>按键 (gamepad1)：A=FL  B=FR  X=RL  Y=RR
 */
@TeleOp(name = "Calib: Motor Direction", group = "Calibration")
public class MotorDirectionTest extends LinearOpMode {
    private static final double TEST_POWER = 0.3;

    @Override
    public void runOpMode() {
        DriveHardware hardware = new DriveHardware(hardwareMap);
        LoopDiagnostics loop = new LoopDiagnostics();
        try {

            telemetry.addLine("按住 A=FL  B=FR  X=RL  Y=RR，一次测一个轮子。");
            telemetry.addLine("该轮应向前转；反了就翻 Constants 里对应的 *_REVERSED。");
            telemetry.update();

            waitForStart();
            if (isStopRequested()) {
                return;
            }

            while (opModeIsActive()) {
                loop.begin();
                double fl = gamepad1.a ? TEST_POWER : 0.0;
                double fr = gamepad1.b ? TEST_POWER : 0.0;
                double rl = gamepad1.x ? TEST_POWER : 0.0;
                double rr = gamepad1.y ? TEST_POWER : 0.0;

                hardware.setPowers(fl, fr, rl, rr);

                telemetry.addLine("A=FL  B=FR  X=RL  Y=RR (powers below apply current *_REVERSED)");
                telemetry.addData("FL / FR", "%.1f / %.1f", fl, fr);
                telemetry.addData("RL / RR", "%.1f / %.1f", rl, rr);
                loop.addTo(telemetry);
                telemetry.update();
            }
        } finally {
            hardware.stop();
        }
    }
}
