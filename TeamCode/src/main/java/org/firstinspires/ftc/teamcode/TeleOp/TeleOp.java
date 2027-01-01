package org.firstinspires.ftc.teamcode.TeleOp;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Modules.Drive;
import org.firstinspires.ftc.teamcode.Modules.Intake;
import org.firstinspires.ftc.teamcode.Modules.Shooter;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "Field Qualifier TeleOp1")
public class TeleOp extends OpMode {

    private Drive drive;
    private Intake intake;
    private Shooter shooter;
    private ElapsedTime runtime = new ElapsedTime();

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        drive = new Drive(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);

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
        shooter.sendTelemetry(telemetry);
        telemetry.addData("Runtime", runtime.toString());
        telemetry.update();
    }
}

