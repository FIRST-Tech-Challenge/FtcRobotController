package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/*
 * ShootingAutonomous with Pedro Pathing doing the driving.
 *
 * Routine: start against the wall facing the open (upward) CELL of our HIVE, aim at its AprilTag,
 * run the usual shoot sequence, then drive around the HIVE frame and park in our LOADING ZONE.
 *
 * Starting spot: centered in front of our HIVE with the back of the robot touching the wall.
 *   Red:  audience wall, facing away from the audience.
 *   Blue: the wall opposite the audience, facing the audience.
 *
 * During init: gamepad 1 X = blue, B = red. Check the alliance on telemetry before starting.
 */
@Autonomous(name = "Pedro Shooting Auto", group = "StarterBot", preselectTeleOp = "Mec BioBuzz StarterBot Teleop")
public class PedroShootingAuto extends BioBuzzRobotBase {

    enum AutoState { TURNING, SPINNING_UP, FEEDING, FIRING, RESET, DRIVING, DONE }

    /*
     * ---- Field positions, for RED (blue is the same path rotated 180 degrees) ----
     * Inches, for the CENTER of the robot. (0, 0) is the corner between the audience wall and the
     * red wall. x goes toward blue, y goes away from the audience. Heading 90 faces away from the
     * audience. Read off Figures 9-2 and 9-3 of the Competition Manual, so check them on a real field.
     */
    private static final double ROBOT_LENGTH_IN = 18; // TODO measure: front to back
    private static final double HEADING = 90;         // same heading the whole way
    private static final double[] START = { 59, ROBOT_LENGTH_IN / 2 }; // centered on the red HIVE, back on the wall
    private static final double[] LANE_START = { 27, 30 };  // lane between the HIVE frame and the red wall's FLOWER
    private static final double[] LANE_END = { 27, 98 };
    // The zone reaches 11 in from the wall. x = 12 puts an 18 in wide robot well inside it but
    // about 3 in off the wall, because touching the wall would lose the LEAVE points.
    private static final double[] PARK = { 12, 108 };

    private static final double PATH_SPEED = 0.5;    // fraction of top speed; raise once it's reliable
    private static final double PATH_TIMEOUT = 10.0;  // stop if the path takes longer than this (blocked)

    // AprilTag IDs on each alliance's HIVE.
    private static final int RED_MIN_TAG = 30, RED_MAX_TAG = 37;
    private static final int BLUE_MIN_TAG = 38, BLUE_MAX_TAG = 45;

    // Turning toward the tag.
    private static final double TURN_GAIN = 0.02;       // turn power per degree of error (tune this)
    private static final double TURN_MAX_POWER = 0.3;
    private static final double TURN_MIN_POWER = 0.08;  // enough to actually move the robot
    private static final double TURN_TOLERANCE_DEG = 2;
    private static final double TURN_TIMEOUT = 5.0;     // shoot anyway if the tag isn't centered by then

    private static final double SPIN_UP_TIMEOUT = 3.0;  // skip the shot if the launcher never gets to speed
    private static final double RESET_DURATION = 0.5;

    private final ElapsedTime runtime = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private AutoState state = AutoState.TURNING;
    private Follower follower;
    private boolean blue = false;
    private String note = "";

    private int shotTarget = LAUNCHER_TARGET_VELOCITY;
    private int shotMin = LAUNCHER_MIN_VELOCITY;

    @Override
    public void init() {
        // Read all encoders in one go each loop, which keeps the loop fast.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        initHardware();
        follower = Constants.create(hardwareMap, PATH_SPEED); // from here on, only Pedro drives the wheels
    }

    @Override
    public void init_loop() {
        if (gamepad1.x) blue = true;
        if (gamepad1.b) blue = false;
        telemetry.addData("ALLIANCE", blue ? "BLUE (press B for red)" : "RED (press X for blue)");
        if (!Constants.TUNED) telemetry.addData("WARNING", "Pedro not tuned: will shoot but NOT drive");
        if (!hasLauncher()) telemetry.addData("WARNING", "left_launcher / right_launcher not configured");
        if (limelight == null) telemetry.addData("WARNING", "limelight not configured");
    }

    @Override
    public void start() {
        minTagId = blue ? BLUE_MIN_TAG : RED_MIN_TAG;
        maxTagId = blue ? BLUE_MAX_TAG : RED_MAX_TAG;

        follower.localizer.update(); // absorb any bumps during init
        follower.setPose(pose(START));
        runtime.reset();
        stateTimer.reset();
        if (limelight != null) limelight.start();
        moveServo(blocker, BLOCKER_UP_POSITION);
        moveServo(collector, COLLECTOR_UP_POSITION);
        if (limelight == null) beginShot(); // nothing to turn toward
    }

    @Override
    public void loop() {
        readTag();

        double intakePower = 0;
        boolean windmillShooting = false;

        switch (state) {
            case TURNING:
                boolean aimed = tagVisible && Math.abs(tagAimDeg) <= TURN_TOLERANCE_DEG;
                if (aimed || stateTimer.seconds() >= TURN_TIMEOUT) {
                    beginShot();
                } else if (tagVisible) {
                    double turn = Math.max(TURN_MIN_POWER, Math.min(TURN_MAX_POWER, Math.abs(tagAimDeg) * TURN_GAIN));
                    // tagAimDeg is positive to the right, but Pedro's positive turn is to the left.
                    follower.manual(0, 0, -Math.copySign(turn, tagAimDeg));
                } else {
                    follower.manual(0, 0, 0); // don't spin blindly when no tag is in view
                }
                break;

            case SPINNING_UP:
                if (getLauncherVelocity() >= shotMin) {
                    changeState(AutoState.FEEDING);
                } else if (stateTimer.seconds() >= SPIN_UP_TIMEOUT) {
                    note = "launcher never reached speed, shot skipped";
                    setLauncherVelocity(0);
                    changeState(AutoState.RESET);
                }
                break;

            case FEEDING:
                intakePower = 1.0;
                windmillShooting = stateTimer.seconds() >= FEED_DURATION - WINDMILL_LEAD_TIME;
                if (stateTimer.seconds() >= FEED_DURATION) {
                    if (transfer != null) transfer.setPosition(TRANSFER_TILT_POSITION);
                    changeState(AutoState.FIRING);
                }
                break;

            case FIRING:
                intakePower = 1.0;
                windmillShooting = true;
                if (stateTimer.seconds() >= FIRE_DURATION) {
                    setLauncherVelocity(0);
                    intakePower = 0;
                    windmillShooting = false;
                    changeState(AutoState.RESET);
                }
                break;

            case RESET:
                if (transfer != null) transfer.setPosition(TRANSFER_STOW_POSITION);
                if (stateTimer.seconds() >= RESET_DURATION) {
                    moveServo(blocker, BLOCKER_DOWN_POSITION);
                    beginDrive();
                }
                break;

            case DRIVING:
                if (!follower.isBusy()) {
                    changeState(AutoState.DONE); // Pedro keeps holding the PARK position
                } else if (stateTimer.seconds() >= PATH_TIMEOUT) {
                    note = "path timed out, robot blocked?";
                    follower.stop();
                    changeState(AutoState.DONE);
                }
                break;

            case DONE:
                break;
        }

        follower.update(); // must run every loop: updates the position and drives the wheels

        if (intake != null) intake.setPower(intakePower);
        if (windmill != null) {
            windmill.setPosition(windmillShooting ? WINDMILL_SHOOTING_POSITION : WINDMILL_GUARDING_POSITION);
        }

        Pose pose = follower.pose();
        telemetry.addData("State", "%s %s", state, note);
        telemetry.addData("Alliance", blue ? "BLUE" : "RED");
        telemetry.addData("Time", "%.1f s", runtime.seconds());
        telemetry.addData("Pose", "x=%.1f y=%.1f heading=%.1f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        addTagTelemetry();
        if (hasLauncher()) telemetry.addData("Launcher", "%.0f / %d", getLauncherVelocity(), shotTarget);
    }

    @Override
    public void stop() {
        mecanumDrive(0, 0, 0);
        if (limelight != null) limelight.stop();
        if (hasLauncher()) setLauncherVelocity(0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPosition(TRANSFER_STOW_POSITION);
        if (windmill != null) windmill.setPosition(WINDMILL_GUARDING_POSITION);
    }

    /** A red-side field position, rotated to blue's side when we are blue. */
    private Pose pose(double[] xy) {
        PoseFactory poses = PoseFactory.degrees();
        if (blue) poses = poses.rotateAround(72, 72, 180);
        return poses.of(xy[0], xy[1], HEADING);
    }

    private void changeState(AutoState next) {
        state = next;
        stateTimer.reset();
    }

    private void beginShot() {
        // Hold this spot while shooting. Holding uses the tuned numbers, so just brake until then.
        if (Constants.TUNED) follower.hold(follower.pose());
        else follower.stop();

        if (!hasLauncher()) {
            changeState(AutoState.RESET);
            return;
        }
        shotTarget = distanceShotVelocity(LAUNCHER_TARGET_VELOCITY);
        shotMin = shotTarget - LAUNCHER_READY_MARGIN;
        setLauncherVelocity(shotTarget);
        changeState(AutoState.SPINNING_UP);
    }

    private void beginDrive() {
        if (!Constants.TUNED) {
            note = "Pedro not tuned, drive skipped";
            changeState(AutoState.DONE);
            return;
        }
        // Start from where the robot really is, since aiming turned it.
        Pose here = follower.pose();
        Pose laneStart = pose(LANE_START);
        Pose laneEnd = pose(LANE_END);
        Pose park = pose(PARK);
        Path route = path(
                line(here, laneStart).linear(here, laneStart),
                line(laneStart, laneEnd).constant(laneStart),
                line(laneEnd, park).constant(park));
        follower.follow(route);
        changeState(AutoState.DRIVING);
    }
}
