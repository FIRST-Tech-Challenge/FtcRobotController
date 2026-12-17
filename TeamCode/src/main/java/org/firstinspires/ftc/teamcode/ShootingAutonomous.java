package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * Shooting autonomous for the BioBuzz StarterBot. Hardware setup and drive math come from
 * BioBuzzRobotBase, so there is nothing to redeclare here.
 *
 * Routine: turn in place so the shooter (not the camera) faces the AprilTag seen by the Limelight, measure the distance to
 * it and pick the launcher speed from the shot map in BioBuzzRobotBase, run the same shoot
 * sequence as the teleop (spin up the launcher, feed, tilt the transfer and fire), reset the
 * windmill and transfer, then drive: forward 0.2 s, strafe 0.3 s, forward 5 s, strafe 0.5 s.
 * If there is no Limelight, or no tag is centered in time, it shoots from where it is, at
 * LAUNCHER_TARGET_VELOCITY when it has no distance to the tag.
 */
@Autonomous(name = "ShootingAutonomous", group = "StarterBot", preselectTeleOp = "Mec BioBuzz StarterBot Teleop")
//@Disabled
public class ShootingAutonomous extends BioBuzzRobotBase {

    enum AutoState { TURNING, SPINNING_UP, FEEDING, FIRING, RESET, FORWARD_1, STRAFE_1, FORWARD_2, STRAFE_2, DONE }

    // How long RESET waits for the windmill and transfer to get back before finishing.
    static final double RESET_DURATION = 0.5;

    // Drive moves after the shot. Positive strafe power is to the right.
    static final double MOVE_POWER = 0.5;
    static final double FORWARD_1_DURATION = 0.2;
    static final double STRAFE_1_DURATION = 0.3;
    static final double FORWARD_2_DURATION = 5.0;
    static final double STRAFE_2_DURATION = 0.5;

    // Turning toward the tag.
    static final double TURN_GAIN = 0.02;       // turn power per degree of error (tune this)
    static final double TURN_MAX_POWER = 0.3;
    static final double TURN_MIN_POWER = 0.08;  // enough to actually move the robot
    static final double TURN_TOLERANCE_DEG = 2; // facing the tag when within this many degrees
    static final double TURN_TIMEOUT = 5.0;     // give up if the tag isn't centered by then

    private final ElapsedTime runtime = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private AutoState state = AutoState.TURNING;

    // Launcher speed for this shot, picked from the tag distance in beginShot().
    private int shotTarget = LAUNCHER_TARGET_VELOCITY;
    private int shotMin = LAUNCHER_MIN_VELOCITY;

    @Override
    public void init() {
        initHardware();
        telemetry.addData("Status", "Initialized");
        if (!hasLauncher()) telemetry.addData("WARNING", "left_launcher / right_launcher not configured");
        if (limelight == null) telemetry.addData("WARNING", "limelight not configured");
    }

    @Override
    public void start() {
        runtime.reset();
        stateTimer.reset();
        if (limelight != null) limelight.start();
        // Raise the blocker and the collector as soon as autonomous starts.
        moveServo(blocker, BLOCKER_UP_POSITION);
        moveServo(collector, COLLECTOR_UP_POSITION);
        // Without a Limelight there is nothing to turn toward, so go straight to the shot.
        if (limelight == null) beginShot();
    }

    @Override
    public void loop() {
        readTag();

        double intakePower = 0;
        boolean windmillShooting = false;

        switch (state) {
            case TURNING:
                if (tagVisible && Math.abs(tagAimDeg) <= TURN_TOLERANCE_DEG) {
                    mecanumDrive(0, 0, 0);
                    beginShot();
                } else if (stateTimer.seconds() >= TURN_TIMEOUT) {
                    mecanumDrive(0, 0, 0);
                    beginShot();
                } else if (tagVisible) {
                    // tagAimDeg is the angle from the SHOOTER (not the camera) to the tag.
                    // Positive means the tag is to the right, and positive rotate turns right.
                    double turn = Math.max(TURN_MIN_POWER, Math.min(TURN_MAX_POWER, Math.abs(tagAimDeg) * TURN_GAIN));
                    mecanumDrive(0, 0, Math.copySign(turn, tagAimDeg));
                } else {
                    // Don't spin blindly when no tag is in view.
                    mecanumDrive(0, 0, 0);
                }
                break;

            case SPINNING_UP:
                if (getLauncherVelocity() >= shotMin) {
                    changeState(AutoState.FEEDING);
                }
                break;

            case FEEDING:
                intakePower = 1.0;
                windmillShooting = stateTimer.seconds() >= FEED_DURATION - WINDMILL_LEAD_TIME;
                if (stateTimer.seconds() >= FEED_DURATION) {
                    changeState(AutoState.FIRING);
                    if (transfer != null) transfer.setPosition(TRANSFER_TILT_POSITION);
                }
                break;

            case FIRING:
                intakePower = 1.0;
                windmillShooting = true;
                if (stateTimer.seconds() >= FIRE_DURATION) {
                    changeState(AutoState.RESET);
                    setLauncherVelocity(0);
                    intakePower = 0;
                    windmillShooting = false;
                }
                break;

            case RESET:
                // Send the windmill and transfer back to their starting positions.
                // (windmillShooting stays false, so the windmill line below holds it at guarding.)
                if (transfer != null) transfer.setPosition(TRANSFER_STOW_POSITION);
                if (stateTimer.seconds() >= RESET_DURATION) {
                    changeState(AutoState.FORWARD_1);
                    // The shot is over: lower the blocker to its starting position.
                    moveServo(blocker, BLOCKER_DOWN_POSITION);
                }
                break;

            case FORWARD_1:
                mecanumDrive(MOVE_POWER, 0, 0);
                if (stateTimer.seconds() >= FORWARD_1_DURATION) changeState(AutoState.STRAFE_1);
                break;

            case STRAFE_1:
                mecanumDrive(0, MOVE_POWER, 0);
                if (stateTimer.seconds() >= STRAFE_1_DURATION) changeState(AutoState.FORWARD_2);
                break;

            case FORWARD_2:
                mecanumDrive(MOVE_POWER, 0, 0);
                if (stateTimer.seconds() >= FORWARD_2_DURATION) changeState(AutoState.STRAFE_2);
                break;

            case STRAFE_2:
                mecanumDrive(0, MOVE_POWER, 0);
                if (stateTimer.seconds() >= STRAFE_2_DURATION) changeState(AutoState.DONE);
                break;

            case DONE:
                mecanumDrive(0, 0, 0);
                break;
        }

        // The intake motor only runs to feed the launcher during the shoot sequence.
        if (intake != null) intake.setPower(intakePower);
        if (windmill != null) {
            windmill.setPosition(windmillShooting ? WINDMILL_SHOOTING_POSITION : WINDMILL_GUARDING_POSITION);
        }

        telemetry.addData("State", state);
        telemetry.addData("Time", "%.1f s", runtime.seconds());
        addTagTelemetry();
        telemetry.addData("Motors", "LF=%.2f RF=%.2f LB=%.2f RB=%.2f", leftFrontPower, rightFrontPower, leftBackPower, rightBackPower);
        if (hasLauncher()) {
            telemetry.addData("Launcher", "%.0f / %d", getLauncherVelocity(), shotTarget);
        }
    }

    private void changeState(AutoState next) {
        state = next;
        stateTimer.reset();
    }

    // Starts the shoot sequence by spinning up the launcher. With no launcher, skip the shot
    // and go straight to the drive moves.
    private void beginShot() {
        if (!hasLauncher()) {
            changeState(AutoState.FORWARD_1);
            return;
        }
        // Lowest speed that still scores from here (see the shot map), or the default with no tag.
        shotTarget = distanceShotVelocity(LAUNCHER_TARGET_VELOCITY);
        shotMin = shotTarget - LAUNCHER_READY_MARGIN;
        setLauncherVelocity(shotTarget);
        changeState(AutoState.SPINNING_UP);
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
}
