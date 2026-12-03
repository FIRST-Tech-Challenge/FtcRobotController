package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.command.Command;
import org.firstinspires.ftc.teamcode.command.CommandScheduler;
import org.firstinspires.ftc.teamcode.command.Move;
import org.firstinspires.ftc.teamcode.command.SequentialCommandGroup;
import org.firstinspires.ftc.teamcode.command.WaitCommand;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.utils.LoopDiagnostics;

/**
 * 自动模板 —— 复制这个开始写你自己的 Autonomous。
 *
 * <p>思路：把动作做成命令，用 {@link SequentialCommandGroup} 串起来，交给 scheduler 跑。
 * 坐标单位 inch、角度单位度；开局位置是 (0, 0, 0)。
 */
@Autonomous(name = "My Auto", group = "Template")
public class MyAuto extends LinearOpMode {

    @Override
    public void runOpMode() {
        // ① 初始化
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        LoopDiagnostics loop = new LoopDiagnostics();
        CommandScheduler scheduler = new CommandScheduler();
        try {
            drive.setSlewEnabled(false);              // 可省略：自动命令已走 raw drive
            Odometry odo = new Odometry(hardwareMap);
            Move move = new Move(drive);

            // 你的动作序列（TODO: 改成你要走的点 / 加机构动作）
            Command routine = new SequentialCommandGroup(
                    move.moveToPosition(odo, 24, 0, 0, 3000),     // 走到 (24, 0)
                    new WaitCommand(0.5),                          // 停 0.5 秒
                    move.moveToPosition(odo, 24, 24, 90, 3000)     // 走到 (24, 24)，转到 90°
                    // TODO: 继续往后加步骤…
            );

            telemetry.addLine("准备好了，按 ▶ START");
            telemetry.update();

            // ② 等开始
            waitForStart();
            if (isStopRequested()) {
                return;
            }
            odo.resetPosition();

            // ③ 跑序列，跑完自动退出
            scheduler.schedule(routine);
            while (opModeIsActive() && scheduler.isScheduled(routine)) {
                loop.begin();
                scheduler.run();                      // 每循环必须调一次
                telemetry.addData("位置", "x %.1f  y %.1f  h %.1f",
                        odo.getX(), odo.getY(), odo.getHeadingDegrees());
                LoopDiagnostics.addCommand(telemetry, "auto ", routine);
                loop.addTo(telemetry);
                telemetry.update();
            }

            scheduler.cancelAll();
            LoopDiagnostics.addCommand(telemetry, "auto ", routine);
            telemetry.update();
        } finally {
            try {
                scheduler.cancelAll();
            } finally {
                drive.stop();
            }
        }
    }
}
