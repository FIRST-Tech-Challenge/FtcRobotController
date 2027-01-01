package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Modules.DriveV2;
import org.firstinspires.ftc.teamcode.Modules.IntakeV2;
import org.firstinspires.ftc.teamcode.Modules.ShooterV3;

@TeleOp(name = "Field Qualifier TeleOp3")
public class TeleOpV3 extends OpMode {

    private DriveV2 drive;
    private IntakeV2 intake;
    private ShooterV3 shooter;
    private ElapsedTime runtime = new ElapsedTime();

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        drive = new DriveV2(hardwareMap);
        intake = new IntakeV2(hardwareMap);
        shooter = new ShooterV3(hardwareMap);

        telemetry.addData("Status", "Initialized Cleanly!");
        telemetry.update();
    }

    @Override
    public void start() {
        drive.setStartPose();
        runtime.reset();
    }

    @Override
    public void loop() {
        drive.update(gamepad1);
        intake.update(gamepad1);
        shooter.update(gamepad1, gamepad2);

        drive.sendTelemetry(telemetry);
        //shooter.sendTelemetry(telemetry);
        telemetry.addData("Runtime", runtime.toString());
        telemetry.update();
    }
}
