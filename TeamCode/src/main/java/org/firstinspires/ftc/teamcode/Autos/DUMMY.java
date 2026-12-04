package org.firstinspires.ftc.teamcode.Autos;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.teamcode.methods.ShootingWaypoints;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.groups.Groups.sequential;

import org.firstinspires.ftc.teamcode.methods.AutoCommands;
import org.firstinspires.ftc.teamcode.methods.BulkReads;
import org.firstinspires.ftc.teamcode.methods.AutoPaths;
import org.firstinspires.ftc.teamcode.methods.OpModeStorage;
import org.firstinspires.ftc.teamcode.methods.Launcher;
import org.firstinspires.ftc.teamcode.methods.Turret;
import org.firstinspires.ftc.teamcode.methods.CoordinateTurretControl;
import org.firstinspires.ftc.teamcode.methods.TuningTurretControl;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "1-DUMMY", group="Red")
public class DUMMY extends OpMode {

    // Same recorded-point controller settings as MainTeleOp.
    private static final long SHOOTING_WINDOW_MS = 3300;
    private final TuningTurretControl aimMotor = new TuningTurretControl(0.140, 1.0, 1.0, 0.150);
    private ShootingWaypoints.Point shootingPoint = AutoPaths.Red2TipPoints.close;
    private Follower follower;
    private AutoCommands autoCommand;
    private Turret turret;
    private DcMotorEx turretMotor;
    private int turretZeroTicks;
    private Launcher launcher;
    private Servo led;
    private BulkReads bulk;

    /** Latch the upcoming stop; do not change solutions while passing other points. */
    private Command selectShootingPoint(ShootingWaypoints.Point point) {
        return Commands.instant(() -> {
            shootingPoint = point;
            launcher.SHOOTING_VELOCITY = point.velocityTicksPerSecond;
            aimMotor.reset();
        });
    }

    private Command autoRoutine() {
        return sequential(
                selectShootingPoint(AutoPaths.Red2TipPoints.close),   // use the recorded CLOSE shooting waypoint (sets flywheel speed + turret aim)
                follow(follower, AutoPaths.Red2TipPaths.thingthing()),   // DRIVE: start (56, 8) -> close shooting spot (58.2, 11.9)
                autoCommand.fWheelTogg,   // flywheel ON
                autoCommand.shooterTogg,   // START shooting (waits for flywheel to reach speed before feeding)
                autoCommand.intakeTogg,   // intake ON to push the preloaded balls up into the shooter
                Commands.waitMs(SHOOTING_WINDOW_MS),   // keep shooting for 3.3s (preload volley)
                autoCommand.shooterTogg,   // STOP shooting (intake stays on)
                follow(follower, AutoPaths.Red2TipPaths.DUMMYPATH())   // DRIVE + PARK: close shooting spot (58.2, 11.9) -> curve through (17, 23) -> park up the left side (12, 94), facing 270 deg
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.update();
        autoCommand = new AutoCommands(hardwareMap);
        autoCommand.enablePacedShooting();
        aimMotor.setVelocityDamping(0.00075);
        shootingPoint = AutoPaths.Red2TipPoints.close;
        launcher = autoCommand.getLauncher();
        launcher.SHOOTING_VELOCITY = shootingPoint.velocityTicksPerSecond;
        bulk = new BulkReads(hardwareMap);   // MANUAL bulk caching; cleared every loop
        turret = new Turret(hardwareMap);
        turretMotor = hardwareMap.get(DcMotorEx.class, "TurretRot");
        led = hardwareMap.get(Servo.class, "led");
        led.setPosition(0.722);   // violet; set once (a per-loop write costs loop time)

        turret.stopRotation();
        // Red2Tip begins with the turret physically forward-zero. Preserve that raw
        // encoder reference across the autonomous-to-TeleOp OpMode transition.
        bulk.clear();   // fresh encoder read for the forward-zero handoff
        turretZeroTicks = turretMotor.getCurrentPosition();
        OpModeStorage.turretForwardZeroTicks = turretZeroTicks;
        OpModeStorage.turretForwardZeroConfirmed = true;

        follower.setPose(AutoPaths.GeneralPoints.startClose);

    }

    @Override
    public void start() {
        aimMotor.reset();
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        bulk.clear();
        Scheduler.execute();
        follower.update();

        double turretAngleDeg = (turretMotor.getCurrentPosition() - (double) turretZeroTicks)
                / CoordinateTurretControl.TICKS_PER_DEGREE;
        double turretSpeed = turretMotor.getVelocity() / CoordinateTurretControl.TICKS_PER_DEGREE;
        double turretError = shootingPoint.turretDeg - turretAngleDeg;
        boolean canAim = OpModeStorage.turretForwardZeroConfirmed
                && turretMotor.getMode() == DcMotor.RunMode.RUN_WITHOUT_ENCODER
                && Double.isFinite(turretSpeed);
        double encoderPower = aimMotor.calculate(System.nanoTime() / 1e9,
                turretError, turretSpeed, canAim);
        // Exact robot-relative recorded angle, with the same sign/limits as MainTeleOp.
        turretMotor.setPower(CoordinateTurretControl.motorPower(turretAngleDeg, encoderPower, -1));

        autoCommand.otherUpdate(follower, shootingPoint);

        telemetry.addData("Recorded shooting waypoint", shootingPoint.id);
        telemetry.addData("Recorded turret target / error", "%.3f / %.3f", shootingPoint.turretDeg, turretError);
        telemetry.addData("Turret state", aimMotor.status);
        telemetry.addData("Turret angle deg", turretAngleDeg);
        telemetry.addData("Turret forward zero confirmed", OpModeStorage.turretForwardZeroConfirmed);
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Current Velo", launcher.getFlywheelVelo());
        telemetry.addData("Target Velo", launcher.getTargetVelocity());
        telemetry.addData("Shooting feed state", autoCommand.getFeedState());
        telemetry.update();
    }

    @Override
    public void stop() {
        aimMotor.reset();
        turret.stopRotation();
        OpModeStorage.autonomousEndPose = follower.pose(); //saves your position in that file
        OpModeStorage.LastAllegiance = "RED";

        autoCommand.stopAll();
    }
}
