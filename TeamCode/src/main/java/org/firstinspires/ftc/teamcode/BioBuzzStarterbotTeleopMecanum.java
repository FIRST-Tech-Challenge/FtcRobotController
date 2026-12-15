/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.gamepad1;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion;

@TeleOp(name = "Mec BioBuzz StarterBot Teleop", group = "StarterBot")
//@Disabled
public class BioBuzzStarterbotTeleopMecanum extends BioBuzzRobotBase {

    enum ShootState { IDLE, SPINNING_UP, FEEDING, FIRING, RESET }

    // How long RESET waits for the windmill and transfer to get back before a new shot can start.
    static final double RESET_DURATION = 0.5;

    double intakePower;
    ShootState shootState = ShootState.IDLE;
    boolean prevSquare = false;
    boolean prevCircle = false;
    boolean prevTriangle = false;
    boolean prevCross = false;
    boolean prevDpadLeft = false;
    boolean prevDpadRight = false;
    boolean prevTrigger = false;
    boolean blockerUp = false;
    // The right trigger steps through these blocker positions: down, middle, up, then back to down.
    static final double[] BLOCKER_PRESETS = { BLOCKER_DOWN_POSITION, BLOCKER_UP_POSITION };
    int blockerPreset = 0;
    boolean collectorDown = false;
    // Launcher speed for the current shot, chosen by the button that started it.
    int shotTarget = LAUNCHER_TARGET_VELOCITY;
    int shotMin = LAUNCHER_MIN_VELOCITY;
    ElapsedTime fireTimer = new ElapsedTime();

    // Smoothed drive commands (see deadzone() and slew()).
    private double fwd, str, rot;

    // Ignore tiny stick readings so the robot doesn't twitch at rest.
    private double deadzone(double v) {
        return Math.abs(v) < 0.05 ? 0 : v;
    }

    // Limit how fast power can change each loop, so starts and stops are smooth.
    private double slew(double target, double current) {
        double maxStep = 0.1; // smaller = smoother, but slower to respond
        return current + Math.max(-maxStep, Math.min(maxStep, target - current));
    }

    @Override
    public void init() {
        initHardware();

        telemetry.addData("Status", "Initialized");
        if (intake == null) telemetry.addData("WARNING", "intake not configured");
        if (launcher == null) telemetry.addData("WARNING", "launcher not configured");
        if (transfer == null) telemetry.addData("WARNING", "transfer not configured");
        if (windmill == null) telemetry.addData("WARNING", "windmill not configured");
        if (blocker == null) telemetry.addData("WARNING", "blocker not configured");
        if (collector == null) telemetry.addData("WARNING", "collector not configured");
    }

    @Override
    public void init_loop() {
    }

    @Override
    public void start() {
        if (limelight != null) limelight.start();
        moveServo(blocker, BLOCKER_DOWN_POSITION);
        moveServo(collector, COLLECTOR_DOWN_POSITION);
    }

    /** Move the blocker to one of BLOCKER_PRESETS and keep blockerUp in step with it. */
    private void setBlockerPreset(int preset) {
        blockerPreset = preset;
        blockerUp = preset == BLOCKER_PRESETS.length - 1;
        moveServo(blocker, BLOCKER_PRESETS[preset]);
    }

    /** End or cancel a shot: stop the launcher and send the windmill and transfer back to start. */
    private void startReset() {
        shootState = ShootState.RESET;
        fireTimer.reset();
        launcher.setVelocity(0);
        if (transfer != null) transfer.setPosition(TRANSFER_STOW_POSITION);
        if (windmill != null) windmill.setPosition(WINDMILL_GUARDING_POSITION);
    }

    @Override
    public void loop() {
        readTag();

        fwd = slew(deadzone(-gamepad1.left_stick_y), fwd);
        str = slew(deadzone(gamepad1.left_stick_x), str);
        rot = slew(deadzone(gamepad1.right_stick_x), rot);
        mecanumDrive(fwd, str, rot);

        if (gamepad1.right_bumper) {
            intakePower = 1.0;
        } else if (gamepad1.left_bumper) {
            intakePower = -1.0;
        } else {
            intakePower = 0.0;
        }

        boolean squarePressed = gamepad1.square && !prevSquare;
        boolean circlePressed = gamepad1.circle && !prevCircle;
        boolean trianglePressed = gamepad1.triangle && !prevTriangle;
        boolean crossPressed = gamepad1.cross && !prevCross;
        prevSquare = gamepad1.square;
        prevCircle = gamepad1.circle;
        prevTriangle = gamepad1.triangle;
        prevCross = gamepad1.cross;
        // Any shoot button starts a shot, and any of them cancels one in progress.
        boolean shootPressed = circlePressed || trianglePressed || crossPressed || r2Pressed;

        switch (shootState) {
            case IDLE:
                if (shootPressed && launcher != null) {
                    if (squarePressed) {
                        shotTarget = LAUNCHER_TARGET_VELOCITY;
                        shotMin = LAUNCHER_MIN_VELOCITY;
                    } else {
                        // Cross picks its speed from the distance to the AprilTag (the lowest
                        // speed that still scores from there), or its fixed speed with no tag.
                        shotTarget = circlePressed ? LAUNCHER_CIRCLE_VELOCITY
                                : trianglePressed ? LAUNCHER_TRIANGLE_VELOCITY
                                : distanceShotVelocity(LAUNCHER_CROSS_VELOCITY);
                        shotMin = shotTarget - LAUNCHER_READY_MARGIN;
                    }
                    shootState = ShootState.SPINNING_UP;
                    launcher.setVelocity(shotTarget);
                }
                break;

            case SPINNING_UP:
                if (shootPressed) {
                    startReset();
                } else if (Math.abs(launcher.getVelocity()) >= shotMin) {
                    shootState = ShootState.FEEDING;
                    fireTimer.reset();
                }
                break;

            case FEEDING:
                intakePower = 1.0;
                if (shootPressed) {
                    startReset();
                } else if (fireTimer.seconds() >= FEED_DURATION) {
                    shootState = ShootState.FIRING;
                    fireTimer.reset();
                    if (transfer != null) transfer.setPosition(TRANSFER_TILT_POSITION);
                }
                break;

            case FIRING:
                intakePower = 1.0;
                if (shootPressed || fireTimer.seconds() >= FIRE_DURATION) {
                    startReset();
                }
                break;

            case RESET:
                // Windmill and transfer go back to their starting positions (set in startReset()
                // and held by the windmill line below). Wait for them, then allow a new shot.
                if (fireTimer.seconds() >= RESET_DURATION) {
                    shootState = ShootState.IDLE;
                    // The sequence is over: lower the blocker to its starting position.
                    setBlockerPreset(0);
                }
                break;
        }

        if (transfer != null) {
            // D-pad up tilts the transfer up, d-pad down puts it back down.
            if (gamepad1.dpad_up) {
                transfer.setPosition(TRANSFER_TILT_POSITION);
            } else if (gamepad1.dpad_down) {
                transfer.setPosition(TRANSFER_STOW_POSITION);
            }
        }

        // D-pad left toggles the blocker up/down, d-pad right toggles the collector down/up.
        // Only send a new position when the button is pressed, like the servo test.
        if (gamepad1.dpad_left && !prevDpadLeft) {
            setBlockerPreset(blockerUp ? 0 : BLOCKER_PRESETS.length - 1);
        }
        // The right trigger steps the blocker through every preset position in turn.
        // The trigger is analog, so count it as pressed once it is pulled past halfway.
        boolean triggerPressed = gamepad1.right_trigger > 0.5;
        if (triggerPressed && !prevTrigger) {
            setBlockerPreset((blockerPreset + 1) % BLOCKER_PRESETS.length);
        }
        prevTrigger = triggerPressed;
        if (gamepad1.dpad_right && !prevDpadRight) {
            collectorDown = !collectorDown;
            moveServo(collector, collectorDown ? COLLECTOR_DOWN_POSITION : COLLECTOR_UP_POSITION);
        }
        prevDpadLeft = gamepad1.dpad_left;
        prevDpadRight = gamepad1.dpad_right;

        if (intake != null) intake.setPower(intakePower);
        if (windmill != null) {
            boolean windmillShooting = shootState == ShootState.FIRING
                    || (shootState == ShootState.FEEDING && fireTimer.seconds() >= FEED_DURATION - WINDMILL_LEAD_TIME);
            windmill.setPosition(windmillShooting ? WINDMILL_SHOOTING_POSITION : WINDMILL_GUARDING_POSITION);
        }

        telemetry.addData("Shoot", shootState);
        telemetry.addData("Stick", "fwd=%.2f strafe=%.2f turn=%.2f", -gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        telemetry.addData("Motors", "LF=%.2f RF=%.2f LB=%.2f RB=%.2f", leftFrontPower, rightFrontPower, leftBackPower, rightBackPower);
        telemetry.addData("Buttons", "RB=%b LB=%b Sq=%b Ci=%b Tr=%b Cr=%b DU=%b DD=%b DL=%b DR=%b", gamepad1.right_bumper, gamepad1.left_bumper, gamepad1.square, gamepad1.circle, gamepad1.triangle, gamepad1.cross, gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_left, gamepad1.dpad_right);
        addTagTelemetry();
        telemetry.addData("Intake", "power=%.1f | %s", intakePower, intake != null ? "OK" : "NOT CONFIGURED");
        if (launcher != null) {
            double speed = Math.abs(launcher.getVelocity());
            telemetry.addData("Launcher", "%.0f / %d %s", speed, shotTarget, speed >= shotMin ? "READY" : "");
        } else {
            telemetry.addData("Launcher", "NOT CONFIGURED");
        }
        if (transfer != null) {
            telemetry.addData("Transfer", "pos=%.2f", transfer.getPosition());
        } else {
            telemetry.addData("Transfer", "NOT CONFIGURED");
        }
        if (windmill != null) {
            telemetry.addData("Windmill", "pos=%.2f", windmill.getPosition());
        } else {
            telemetry.addData("Windmill", "NOT CONFIGURED");
        }
        telemetry.addData("Blocker", blocker != null ? String.format("preset %d/%d pos=%.2f", blockerPreset + 1, BLOCKER_PRESETS.length, blocker.getPosition()) : "NOT CONFIGURED");
        telemetry.addData("Collector", collector != null ? String.format("%s pos=%.2f", collectorDown ? "DOWN" : "UP", collector.getPosition()) : "NOT CONFIGURED");
    }

    @Override
    public void stop() {
        if (limelight != null) limelight.stop();
    }
}
if (gamepad1.square)
