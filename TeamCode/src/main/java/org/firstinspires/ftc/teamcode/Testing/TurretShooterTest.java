
package org.firstinspires.ftc.teamcode.Testing;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import static org.firstinspires.ftc.teamcode.Modules.RobotConfig.POLLEN_FLYWHEEL_VELOCITY;

@TeleOp(name = "Turret Shooter Test")
public class TurretShooterTest extends OpMode {

    private DcMotorEx turretShooter;
    private VoltageSensor batteryVoltage;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        turretShooter = hardwareMap.get(
                DcMotorEx.class, "turretShooter"
        );
        turretShooter.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        turretShooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        batteryVoltage = hardwareMap.voltageSensor.iterator().next();

        telemetry.setMsTransmissionInterval(20);
    }

    @Override
    public void start() {
        turretShooter.setVelocity(POLLEN_FLYWHEEL_VELOCITY);
    }

    @Override
    public void loop() {
        turretShooter.setVelocity(POLLEN_FLYWHEEL_VELOCITY);

        telemetry.addData("Current Velocity", turretShooter.getVelocity());

        telemetry.addData("Current (Amps)",
                turretShooter.getCurrent(CurrentUnit.AMPS));

        telemetry.addData("Voltage", batteryVoltage.getVoltage());

        telemetry.update();
    }

    @Override
    public void stop() {
        turretShooter.setVelocity(0.0);
    }
}
