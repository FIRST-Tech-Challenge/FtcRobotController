package org.firstinspires.ftc.teamcode.Autos;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.groups.Groups.sequential;

import org.firstinspires.ftc.teamcode.methods.AutoCommands;
import org.firstinspires.ftc.teamcode.methods.BulkReads;
import org.firstinspires.ftc.teamcode.methods.AutoPaths;
import org.firstinspires.ftc.teamcode.methods.OpModeStorage;
import org.firstinspires.ftc.teamcode.methods.PathVisualizer;
import org.firstinspires.ftc.teamcode.methods.Transfer;
import org.firstinspires.ftc.teamcode.methods.Launcher;
import org.firstinspires.ftc.teamcode.methods.Turret;
import org.firstinspires.ftc.teamcode.methods.CoordinateAim;
import org.firstinspires.ftc.teamcode.methods.CoordinateTurretControl;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Red1TipFar", group="Red")
public class Red1TipFar extends OpMode {

    //private PathVisualizer visualizer;

    private Follower follower;
    private AutoCommands autoCommand;
    private Turret turret;
    private DcMotorEx turretMotor;
    private int turretZeroTicks;
    private Launcher launcher;
    private Servo led;
    private BulkReads bulk;
    //private Transfer transfer;

    // Path timeouts = guessed drive time + 1.5s. On timeout the routine moves on;
    // the follower keeps correcting toward that path's end until the next path starts.
    private static final long START_TO_SHOOT_TIMEOUT_MS = 1000 + 1500;        // ~6 in short hop
    private static final long SHOOT_TO_FLOWER_WAIT_TIMEOUT_MS = 2000 + 1500;  // ~16 in + ~190 deg turn
    private static final long FLOWER_WAIT_TO_COLLECT_TIMEOUT_MS = 3000 + 1500; // ~23 in at 40% speed
    private static final long COLLECT_CREEP_TIMEOUT_MS = 1200 + 1500;         // ~15 in
    private static final long PARK_TIMEOUT_MS = 700 + 1500;                   // ~3 in at 80% speed

    private double kP = 0.02;
    private double kD = 0.0;

    private final ElapsedTime yawTimer = new ElapsedTime();
    private boolean haveLastHeading = false;

    private double lastHeadingRad = 0;
    private double robotYawRateDegPerSec = 0;

    private double yawRateDegPerSec;

    private void readYaw(double headingRad) {
        double dt = yawTimer.seconds();
        yawTimer.reset();
        yawRateDegPerSec = Double.NaN;
        if (haveLastHeading && Double.isFinite(headingRad)
                && dt >= 0.005 && dt <= 0.25) {
            double delta = Math.atan2(
                    Math.sin(headingRad - lastHeadingRad),
                    Math.cos(headingRad - lastHeadingRad));
            yawRateDegPerSec = Math.toDegrees(delta / dt);
        }
        lastHeadingRad = headingRad;
        haveLastHeading = Double.isFinite(headingRad);
    }

    private Command autoRoutine() {
        return sequential(
                autoCommand.toggleAuto,   // turret auto mode ON (toggle)
                autoCommand.fWheelTogg,   // flywheel ON - start spinning up to shooting speed
                follow(follower, AutoPaths.Opp.startToShoot())
                        .raceWith(Commands.waitMs(START_TO_SHOOT_TIMEOUT_MS)),   // DRIVE: far start (61.4, 133.4) -> far shooting spot (57, 130), facing 270 deg
                Commands.waitMs(5000),   // wait 5s before shooting
                autoCommand.shooterTogg,   // START shooting (feed balls into the flywheel)
                autoCommand.intakeTogg,   // intake ON to push the preloaded balls up into the shooter
                Commands.waitMs(1500),   // keep shooting for 1.5s (preload volley)
                autoCommand.intakeTogg,   // intakeTogg again - NOTE: intakeTogg only turns collecting ON, so this does NOT stop the intake
                autoCommand.shooterTogg,   // STOP shooting
                autoCommand.toggleAuto,   // turret auto mode OFF (toggle)
                follow(follower, AutoPaths.Opp.shootToFlowerWait())
                        .raceWith(Commands.waitMs(SHOOT_TO_FLOWER_WAIT_TIMEOUT_MS)),   // DRIVE: far shooting spot (57, 130) -> far flower wait spot (47, 117), turning to 80 deg
                autoCommand.rampTogg,   // ramp UP -> DOWN
                autoCommand.flowerCollectFarShootFS(follower),   // COLLECT + SHOOT at far flower: intake on, drive in to (47, 127.5), shoot 1s, jiggle, wait 0.5s, half-jiggle back to (47, 125), START shooting for 1.5s, drive back to wait spot (shooter is left ON)
                follow(   // DRIVE: far flower wait spot (47, 117) -> collect spot (26, 126) at 40% speed
                        follower, AutoPaths.Opp.flowerWaitToCollect()
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.4))
                ).raceWith(Commands.waitMs(FLOWER_WAIT_TO_COLLECT_TIMEOUT_MS)),
                autoCommand.rampTogg,   // ramp DOWN -> UP
                follow(follower, AutoPaths.Opp.collectCreep())
                        .raceWith(Commands.waitMs(COLLECT_CREEP_TIMEOUT_MS)),   // DRIVE: creep from collect spot (26, 126) -> (15, 116)
                follow(   // DRIVE + PARK: (15, 116) -> park (15, 113) at 80% speed
                        follower, AutoPaths.Opp.park()
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.8))
                ).raceWith(Commands.waitMs(PARK_TIMEOUT_MS))
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.update();
        autoCommand = new AutoCommands(hardwareMap);
        bulk = new BulkReads(hardwareMap);   // MANUAL bulk caching; cleared every loop
        turret = new Turret(hardwareMap);
        turretMotor = hardwareMap.get(DcMotorEx.class, "TurretRot");
        launcher = autoCommand.getLauncher();
        led = hardwareMap.get(Servo.class, "led");
        led.setPosition(0.722);   // violet; set once (a per-loop write costs loop time)

        turret.stopRotation();
        // This auto begins with the turret physically forward-zero. Preserve that raw
        // encoder reference across the autonomous-to-TeleOp OpMode transition.
        bulk.clear();   // fresh encoder read for the forward-zero handoff
        turretZeroTicks = turretMotor.getCurrentPosition();
        OpModeStorage.turretForwardZeroTicks = turretZeroTicks;
        OpModeStorage.turretForwardZeroConfirmed = true;

        follower.setPose(AutoPaths.GeneralPoints.startFar);

       // transfer = new Transfer(hardwareMap);



        /*visualizer = new PathVisualizer(
                AutoPaths.Opp.startToShoot(),
                AutoPaths.Opp.shootToFlowerWait(),
                AutoPaths.Opp.flowerWaitToCollect(),
                AutoPaths.Opp.collectCreep(),
                AutoPaths.Opp.park()
        );*/

        //visualizer.drawNow(follower.pose());
    }
@Override
    public void start() {
        schedule(autoRoutine());
        turret.mainPD.reset();
        haveLastHeading = false;
        yawTimer.reset();

        //Turret.ROT_MAX_POWER = 0.35;
        //Turret.ROBOT_YAW_FF_GAIN = 0.002;

        //visualizer.startRecording(follower.pose());
    }

    @Override
    public void loop() {
        bulk.clear();   // FIRST: one bulk read per hub for all encoders
        Scheduler.execute();
        //turret.update();
        //transfer.update();
        turret.update();
        follower.update();

        telemetry.addData("Auto?", turret.isTurretAuto());

        turret.mainPD.updateRobotTranslationFromPose(
                follower.pose().x(), follower.pose().y(), follower.pose().heading());

        //visualizer.recordPose(follower.pose());
        //visualizer.draw(follower.pose());

        readYaw(follower.pose().heading());


        /*if (!launcher.getFault().isEmpty()) {
            intake.stop();
        }*/

        //follower.pose().heading()


        CoordinateAim.Result aim = CoordinateAim.calculate(
                follower.pose().x(), follower.pose().y(), follower.pose().heading(),
                62.4, 82.3);
        double turretAngleDeg = (turretMotor.getCurrentPosition() - (double) turretZeroTicks)
                / CoordinateTurretControl.TICKS_PER_DEGREE;
        CoordinateTurretControl.Result control = CoordinateTurretControl.calculate(
                aim.relativeBearingDeg, turretAngleDeg, 1, 0.04);
        if (aim.valid && control.reachable) {
            double power = CoordinateTurretControl.motorPower(turretAngleDeg, control.power, -1);
            turret.setRotationPower(power);
        } else {
            turret.stopRotation();
        }
        telemetry.addData("Coordinate target bearing", aim.relativeBearingDeg);
        telemetry.addData("Coordinate turret error", control.errorDeg);

        autoCommand.otherUpdate(follower);

        autoCommand.updateTransfer();


        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Current Velo", launcher.getFlywheelVelo());
        telemetry.addData("Target Velo", launcher.getTargetVelocity());
        telemetry.addData("Shooting feed state", autoCommand.getFeedState());

        turret.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        //turret.stop();
        OpModeStorage.autonomousEndPose = follower.pose(); //saves your position in that file
        OpModeStorage.LastAllegiance = "RED";

        autoCommand.stopAll();
    }
}
