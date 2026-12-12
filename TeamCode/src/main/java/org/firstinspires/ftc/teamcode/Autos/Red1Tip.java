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

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.groups.Groups.sequential;

import org.firstinspires.ftc.teamcode.methods.AutoCommands;
import org.firstinspires.ftc.teamcode.methods.BulkReads;
import org.firstinspires.ftc.teamcode.methods.AutoPaths;
import org.firstinspires.ftc.teamcode.methods.OpModeStorage;
import org.firstinspires.ftc.teamcode.methods.Launcher;
import org.firstinspires.ftc.teamcode.methods.ShootingWaypoints;
import org.firstinspires.ftc.teamcode.methods.Turret;
import org.firstinspires.ftc.teamcode.methods.CoordinateTurretControl;
import org.firstinspires.ftc.teamcode.methods.TuningTurretControl;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Red1Tip", group="Red")
public class Red1Tip extends OpMode {

    // Same recorded-point shooting as the end of Red2Tip.
    private static final long SHOOTING_WINDOW_MS = 3300;
    // Path timeouts = guessed drive time + 1.5s. On timeout the routine moves on;
    // the follower keeps correcting toward that path's end until the next path starts.
    private static final long START_TO_SHOOT_TIMEOUT_MS = 1000 + 1500;   // ~8 in short hop
    private static final long PARK_TIMEOUT_MS = 2500 + 1500;            // ~48 in + 90 deg turn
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
                autoCommand.fWheelTogg,   // flywheel ON - start spinning up while driving
                follow(follower, AutoPaths.Red2TipPaths.thingthing())
                        .raceWith(Commands.waitMs(START_TO_SHOOT_TIMEOUT_MS)),   // DRIVE: start (56, 8) -> recorded close shooting spot (59.5, 15.2), timeout 2.5s
                selectShootingPoint(AutoPaths.Red2TipPoints.close),   // latch the recorded CLOSE waypoint (turret angle + flywheel speed)
                autoCommand.shooterTogg,   // START shooting (waits for flywheel to reach speed before feeding)
                autoCommand.intakeTogg,   // intake ON to push the preloaded balls up into the shooter
                Commands.waitMs(SHOOTING_WINDOW_MS),   // keep shooting for 3.3s (preload volley)
                autoCommand.stopShooter,   // STOP shooting and stop the feed
                follow(follower, AutoPaths.Corner.park())
                        .raceWith(Commands.waitMs(PARK_TIMEOUT_MS))   // DRIVE + PARK: recorded close spot -> corner park (12, 10), turning to 180 deg, timeout 4s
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
        // This auto begins with the turret physically forward-zero. Preserve that raw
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
