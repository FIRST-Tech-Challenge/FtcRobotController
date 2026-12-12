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

@Autonomous(name = "Red3Tip", group="Red")
public class Red3Tip extends OpMode {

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
                follow(follower, AutoPaths.GeneralPaths.startToShootClose()),   // DRIVE: start (56, 8) -> close shooting spot (56, 12), facing 90 deg
                Commands.waitMs(1000),   // wait 1s for the robot to settle / flywheel to reach speed
                autoCommand.shooterTogg,   // START shooting (feed balls into the flywheel)
                autoCommand.intakeTogg,   // intake ON to push the preloaded balls up into the shooter
                Commands.waitMs(1500),   // keep shooting for 1.5s (preload volley)
                autoCommand.intakeTogg,   // intakeTogg again - NOTE: intakeTogg only turns collecting ON, so this does NOT stop the intake
                autoCommand.shooterTogg,   // STOP shooting
                follow(follower, AutoPaths.GeneralPaths.shootCloseToFlowerWait()),   // DRIVE: close shooting spot (56, 12) -> close flower wait spot (33, 46.5), turning to 180 deg
                autoCommand.flowerCollectClose(follower),   // COLLECT at close flower: intake on, ramp DOWN, drive in to (12, 48.5), jiggle, wait 2s, back out to wait spot at 20% speed, ramp to HOLD
                autoCommand.intakeTogg,   // intake ON (it is already on)
                autoCommand.toggleAuto,   // turret auto mode OFF (toggle)
                follow(follower, AutoPaths.TweaTip.flowerWaitToShoot()   // DRIVE: close flower wait spot (33, 46.5) -> 3Tip shooting spot (36, 12), facing 180 deg, at 60% speed
                        .with(Constants.foresightConfig.maxPathSpeed.at(0.6))
                ),
                autoCommand.intakeTogg,   // intake ON (it is already on)
                Commands.waitMs(2500),   // wait 2.5s
                autoCommand.shooterTogg,   // START shooting
                Commands.waitMs(2000),   // keep shooting for 2s
                autoCommand.shooterTogg,   // STOP shooting
                autoCommand.rampTogg,   // ramp from HOLD back to UP
                follow(follower, AutoPaths.TweaTip.WallTo()),   // DRIVE: 3Tip shooting spot (36, 12) -> corner collect (9, 8.5)
                autoCommand.shooterTogg,   // START shooting
                autoCommand.waitForFeedMs(50),   // wait until the feed actually starts, then 50ms more (short shot pulse)
                autoCommand.shooterTogg,   // STOP shooting
                Commands.waitMs(500),   // wait 0.5s
                parallel(   // do these at the same time:
                        follow(follower, AutoPaths.TweaTip.WallFro()),   // DRIVE: corner collect (9, 8.5) -> back to 3Tip shooting spot (36, 12)
                        sequential(   // ...while driving:
                                Commands.waitMs(500),   // wait 0.5s into the drive
                                autoCommand.rampTogg   // ramp UP -> DOWN
                        )
                ),
                autoCommand.shooterTogg,   // START shooting
                Commands.waitMs(2000),   // keep shooting for 2s
                autoCommand.shooterTogg,   // STOP shooting
                follow(follower, AutoPaths.TweaTip.park())   // DRIVE + PARK: 3Tip shooting spot (36, 12) -> park (10, 90), facing 270 deg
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

        follower.setPose(AutoPaths.GeneralPoints.startClose);
    }
    @Override
    public void start() {
        schedule(autoRoutine());
        turret.mainPD.reset();
        haveLastHeading = false;
        yawTimer.reset();

    }

    @Override
    public void loop() {
        bulk.clear();   // FIRST: one bulk read per hub for all encoders
        Scheduler.execute();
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
        OpModeStorage.autonomousEndPose = follower.pose(); //saves your position in that file
        OpModeStorage.LastAllegiance = "RED";

        autoCommand.stopAll();
    }
}
