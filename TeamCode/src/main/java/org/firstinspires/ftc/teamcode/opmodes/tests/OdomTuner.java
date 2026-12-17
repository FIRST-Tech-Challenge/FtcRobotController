package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * ODOM TUNER - measures the values OdomConfig needs for the Odom TeleOp.
 *
 * Controls (gamepad1, every page)
 *   DPAD LEFT / RIGHT .. previous / next page
 *   DPAD UP ............ APPLY this page's results to the live OdomConfig values (lost on app restart:
 *                        copy the printed numbers into OdomConfig.java)
 *   BACK (hold 0.5 s) .. corner reset (robot flush in a corner)
 *   INIT: B = red, X = blue (only picks the corner-reset heading)
 *
 * Pages
 *   0 ODOMETRY CHECK ...... drive around, corner reset, measure a distance against tape
 *   1 POD OFFSETS (SPIN) .. A = arm, hold LEFT/RIGHT BUMPER to spin N whole turns -> pod offsets
 *   2 SPEED / BRAKING ..... hold Y/A/X/B/LB/RB -> speed per power for each axis + stopping deceleration
 *   3 DRIVE ASSIST ........ A = measure idle noise, X = assist on/off, tune comp gains on the dashboard
 *   4 LIMELIGHT + TILT .... tilt servo, ty slope calibration (X), capture a shooting spot (A)
 *   5 FLOWER DOCK ......... park at a flower by hand, A = capture dock distance / offsets, X/Y run flower motor
 *   6 NAV TEST ............ X/Y pick target, hold RIGHT BUMPER to drive there with the real follower
 */
@Config
@TeleOp(name = "Odom Tuner", group = "Odom")
public class OdomTuner extends LinearOpMode {

    public static double TEST_POWER = 0.6;
    public static double TEST_YAW_POWER = 0.4;
    public static double TEST_SETTLE_S = 0.7;
    public static double TEST_RUN_S = 1.6;
    public static double SPIN_POWER = 0.3;
    public static double SPIN_TURNS = 5;
    public static double NOISE_S = 3.0;
    public static double LL_CAL_STEP = 0.05;

    private static final String[] PAGES = {
            "0 ODOMETRY CHECK", "1 POD OFFSETS (SPIN TEST)", "2 SPEED / BRAKING", "3 DRIVE ASSIST / DRIFT",
            "4 LIMELIGHT + TILT + SHOOT SPOT", "5 FLOWER DOCK", "6 NAV TEST"
    };
    private static final String[] TARGET_NAMES = {
            "Flower 0 approach", "Flower 1 approach", "Flower 2 approach", "Flower 3 approach",
            "Flower 0 dock", "Flower 1 dock", "Flower 2 dock", "Flower 3 dock",
            "Shoot Red Scoring", "Shoot Red Audience", "Shoot Blue Scoring", "Shoot Blue Audience"
    };

    // hardware
    private DcMotor FL, BL, FR, BR;
    private DcMotorEx flower;
    private Servo limelightServo, lightRight, lightLeft;
    private Limelight3A limelight;
    private GoBildaPinpointDriver pinpoint;
    private FtcDashboard dashboard;

    private OdomLib.Tracker tracker;
    private OdomLib.LimelightTilt tilt;
    private final OdomLib.Assist assist = new OdomLib.Assist();
    private final OdomLib.Follower follower = new OdomLib.Follower();
    private final OdomLib.LLData ll = new OdomLib.LLData();

    private final ElapsedTime runtime = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double dt = 0.02, now = 0, lastPacket = 0;

    private int alliance = OdomTeleOp.ALLIANCE_RED;
    private int page = 0;
    private final List<String> lines = new ArrayList<>();
    private double cAx, cLat, cYaw, flowerPwr;
    private boolean useAssist = false;
    private boolean applyReq = false;
    private double backHold = 0, flashUntil = 0;
    private boolean resetLatched = false;

    private final OdomLib.Btn bL = new OdomLib.Btn(), bR = new OdomLib.Btn(), bUp = new OdomLib.Btn(),
            bA = new OdomLib.Btn(), bX = new OdomLib.Btn(), bY = new OdomLib.Btn(), bB = new OdomLib.Btn(),
            bLB = new OdomLib.Btn(), bRB = new OdomLib.Btn();

    // page 0
    private boolean hasMark = false;
    private double markX, markY, markH;

    // page 1 (spin)
    private boolean spinArmed = false;
    private double spinPrevH = 0, spinTotal = 0;
    private int spinBaseX, spinBaseY;

    // page 2 (speed)
    private int runDir = -1;
    private double runT, sumSpeed;
    private int nSamples;
    private final double[] spp = new double[6];
    private boolean stopping;
    private double stopT, stopV0, stopX, stopY;
    private double decelAny = 0;

    // page 3 (assist)
    private boolean noiseRun = false, noiseDone = false;
    private double noiseT, maxF, maxL, maxW;

    // page 4 (limelight)
    private boolean tiltTrack = false;
    private double servoPos = OdomConfig.LL_SERVO_HOME;
    private int calState = 0;
    private double calT, calTy1, calP1, calSum;
    private int calN;
    private double calSlope = Double.NaN;
    private boolean haveShot = false;
    private int shotCluster;
    private double shotX, shotY, shotH, shotRange, shotTx, shotTy, shotServo;

    // page 5 (flower)
    private boolean haveFlower = false;
    private double fDist, fTang, fSideDeg;

    // page 6 (nav test)
    private int navIdx = 0;
    private boolean navRunning = false;
    private double navT;
    private String navResult = "";

    @Override
    public void runOpMode() {
        dashboard = FtcDashboard.getInstance();
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);

        FL = hardwareMap.get(DcMotor.class, "FL");
        BL = hardwareMap.get(DcMotor.class, "BL");
        FR = hardwareMap.get(DcMotor.class, "FR");
        BR = hardwareMap.get(DcMotor.class, "BR");
        FL.setDirection(DcMotor.Direction.REVERSE);
        BL.setDirection(DcMotor.Direction.REVERSE);
        FR.setDirection(DcMotor.Direction.FORWARD);
        BR.setDirection(DcMotor.Direction.FORWARD);
        FL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flower = hardwareMap.get(DcMotorEx.class, "flower");
        flower.setDirection(DcMotor.Direction.REVERSE);
        flower.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        limelightServo = hardwareMap.get(Servo.class, "limelightservo");
        lightLeft = hardwareMap.get(Servo.class, "lightLeft");
        lightRight = hardwareMap.get(Servo.class, "lightRight");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        tracker = new OdomLib.Tracker(pinpoint);
        tracker.configure();
        tilt = new OdomLib.LimelightTilt(limelightServo);
        limelightServo.setPosition(OdomConfig.LL_SERVO_HOME);
        limelight.pipelineSwitch(OdomTeleOp.pythonPipeline);
        limelight.start();
        dashboard.startCameraStream(limelight, 10);

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.b) alliance = OdomTeleOp.ALLIANCE_RED;
            if (gamepad1.x) alliance = OdomTeleOp.ALLIANCE_BLUE;
            tracker.update(0.02);
            telemetry.addLine("<b>ODOM TUNER</b>  alliance: " + (alliance == OdomTeleOp.ALLIANCE_RED ? "RED" : "BLUE")
                    + " (B = red, X = blue)");
            telemetry.addLine("Pinpoint: " + tracker.faultText);
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) return;

        runtime.reset();
        loopTimer.reset();
        spinPrevH = tracker.h;

        while (opModeIsActive()) {
            dt = OdomLib.clamp(loopTimer.seconds(), 0.001, 0.1);
            loopTimer.reset();
            now = runtime.seconds();

            tracker.update(dt);
            OdomLib.readLL(limelight, ll, OdomTeleOp.maxStalenessMs);

            cAx = cLat = cYaw = 0;
            flowerPwr = 0;
            lines.clear();
            useAssist = false;
            applyReq = bUp.hit(gamepad1.dpad_up);

            if (bL.hit(gamepad1.dpad_left)) changePage(-1);
            if (bR.hit(gamepad1.dpad_right)) changePage(1);
            cornerReset();

            // keep per-loop edge detectors fresh for every page
            boolean hA = bA.hit(gamepad1.a), hX = bX.hit(gamepad1.x), hY = bY.hit(gamepad1.y);
            boolean hLB = bLB.hit(gamepad1.left_bumper), hRB = bRB.hit(gamepad1.right_bumper);
            bB.hit(gamepad1.b);

            switch (page) {
                case 0: page0(hA); break;
                case 1: page1(hA); break;
                case 2: page2(); break;
                case 3: page3(hA, hX); break;
                case 4: page4(hA, hX, hY, hLB, hRB); break;
                case 5: page5(hA); break;
                default: page6(hX, hY); break;
            }

            applyDrive();
            if (page != 4) tilt.update(false, 0, false, now);
            flower.setPower(flowerPwr);
            lightRight.setPosition(ledColor());
            lightLeft.setPosition(0.0);
            show();
        }
        stopMotors();
        limelight.stop();
        dashboard.stopCameraStream();
    }

    // ---------------------------------------------------------
    private void L(String s) {
        lines.add(s);
    }

    private static String f(String fmt, Object... a) {
        return String.format(Locale.US, fmt, a);
    }

    private void stopMotors() {
        FL.setPower(0);
        FR.setPower(0);
        BL.setPower(0);
        BR.setPower(0);
    }

    private void changePage(int d) {
        page = (page + d + PAGES.length) % PAGES.length;
        runDir = -1;
        stopping = false;
        spinArmed = false;
        noiseRun = false;
        calState = 0;
        navRunning = false;
        follower.clear();
        stopMotors();
    }

    private void manualDrive() {
        cAx = -gamepad1.left_stick_y;
        cLat = gamepad1.left_stick_x;
        cYaw = OdomTeleOp.turnspeed * gamepad1.right_stick_x;
    }

    private void applyDrive() {
        double ax = cAx, lat = cLat, yaw = cYaw;
        if (useAssist) {
            assist.apply(tracker, cAx, cLat, cYaw, true, dt);
            ax = assist.out[0];
            lat = assist.out[1];
            yaw = assist.out[2];
        }
        double[] p = OdomLib.mix(ax, lat, yaw, OdomConfig.NORMALIZE_DRIVE_POWERS);
        FL.setPower(p[0]);
        FR.setPower(p[1]);
        BL.setPower(p[2]);
        BR.setPower(p[3]);
    }

    private void cornerReset() {
        if (gamepad1.back) {
            backHold += dt;
            if (backHold >= OdomConfig.CORNER_RESET_HOLD_S && !resetLatched) {
                double hDeg = OdomConfig.CORNER_SNAP_HEADING
                        ? Math.round(Math.toDegrees(tracker.h) / 90.0) * 90.0
                        : (alliance == OdomTeleOp.ALLIANCE_RED ? OdomConfig.CORNER_HEADING_RED_DEG : OdomConfig.CORNER_HEADING_BLUE_DEG);
                int sx, sy;
                if (tracker.referenced && !tracker.fault) {
                    sx = tracker.x >= 0 ? 1 : -1;
                    sy = tracker.y >= 0 ? 1 : -1;
                } else if (alliance == OdomTeleOp.ALLIANCE_RED) {
                    sx = OdomConfig.CORNER_DEFAULT_RED_SX;
                    sy = OdomConfig.CORNER_DEFAULT_RED_SY;
                } else {
                    sx = OdomConfig.CORNER_DEFAULT_BLUE_SX;
                    sy = OdomConfig.CORNER_DEFAULT_BLUE_SY;
                }
                tracker.resetToCorner(sx, sy, Math.toRadians(hDeg));
                resetLatched = true;
                flashUntil = now + 0.7;
            }
        } else {
            backHold = 0;
            resetLatched = false;
        }
    }

    private double ledColor() {
        boolean on = (((int) (now * OdomConfig.LED_BLINK_HZ * 2)) % 2) == 0;
        if (now < flashUntil) return 1.0;
        if (backHold > 0.05) return 0.722;
        if (tracker.fault) return 0.28;
        if (!tracker.referenced) return on ? 0.32 : 0.0;
        return 0.5;
    }

    // =========================================================
    // PAGE 0  ODOMETRY CHECK
    // =========================================================
    private void page0(boolean hitA) {
        manualDrive();
        if (hitA) {
            markX = tracker.x;
            markY = tracker.y;
            markH = tracker.h;
            hasMark = true;
        }
        L("Drive freely. Push the robot FLUSH into a corner and hold <b>BACK</b> to set the pose.");
        L("Then push it to the other corners: x/y should read about +/-(72 - half the robot).");
        L("<b>A</b> = set a mark. Push the robot a measured distance (e.g. 48 in. on tile seams) and compare.");
        if (hasMark) {
            L(f("since mark: <b>%.2f in</b>   heading change %.1f&deg;", Math.hypot(tracker.x - markX, tracker.y - markY),
                    Math.toDegrees(OdomLib.wrap(tracker.h - markH))));
        }
        L("If distance reads wrong by a constant ratio, POD_TICKS_PER_MM or the pod model is wrong.");
    }

    // =========================================================
    // PAGE 1  POD OFFSETS (spin test)
    // =========================================================
    private void page1(boolean hitA) {
        double dH = OdomLib.wrap(tracker.h - spinPrevH);
        spinPrevH = tracker.h;
        if (spinArmed) spinTotal += dH;

        if (hitA) {
            spinArmed = true;
            spinTotal = 0;
            spinBaseX = pinpoint.getEncoderX();
            spinBaseY = pinpoint.getEncoderY();
        }
        double target = 2 * Math.PI * SPIN_TURNS;
        if (spinArmed && Math.abs(spinTotal) < target) {
            if (gamepad1.left_bumper) cYaw = -SPIN_POWER;       // counter-clockwise
            else if (gamepad1.right_bumper) cYaw = SPIN_POWER;  // clockwise
        }

        L("1. Set the robot down, press <b>A</b> to arm.  2. Hold <b>LB</b> (CCW) or <b>RB</b> (CW): it spins " + (int) SPIN_TURNS
                + " whole turns and stops.");
        L("Spin on a smooth floor; wheel slip does not matter, only the pods do.");
        if (spinArmed) {
            double turns = spinTotal / (2 * Math.PI);
            double dxMm = (pinpoint.getEncoderX() - spinBaseX) / OdomConfig.POD_TICKS_PER_MM;
            double dyMm = (pinpoint.getEncoderY() - spinBaseY) / OdomConfig.POD_TICKS_PER_MM;
            L(f("turns: <b>%.2f</b>   X pod moved %.1f mm   Y pod moved %.1f mm", turns, dxMm, dyMm));
            if (Math.abs(spinTotal) > 2 * Math.PI) {
                // X pod reads  -(its sideways offset) * dTheta ;  Y pod reads  +(its forward offset) * dTheta
                double sugX = -dxMm / spinTotal;
                double sugY = dyMm / spinTotal;
                double frac = Math.abs(turns - Math.rint(turns));
                L(f("suggested <b>POD_X_OFFSET_MM = %.1f</b>   <b>POD_Y_OFFSET_MM = %.1f</b>", sugX, sugY));
                L(f("current: %.1f / %.1f", OdomConfig.POD_X_OFFSET_MM, OdomConfig.POD_Y_OFFSET_MM));
                if (frac > 0.1) L("<font color='#FFA040'>not a whole number of turns: result is less accurate</font>");
                L("Verify: after applying, repeat. Pods should now read the same offsets back, and pose x/y should barely move.");
                if (applyReq) {
                    OdomConfig.POD_X_OFFSET_MM = sugX;
                    OdomConfig.POD_Y_OFFSET_MM = sugY;
                    OdomConfig.APPLY_POD_OFFSETS = true;
                    tracker.configure();
                    L("<font color='#40E040'>APPLIED</font>");
                }
            }
        }
        L(f("pose x %.1f  y %.1f", tracker.x, tracker.y));
    }

    // =========================================================
    // PAGE 2  SPEED / BRAKING
    // =========================================================
    private int heldDir() {
        if (gamepad1.y) return 0;
        if (gamepad1.a) return 1;
        if (gamepad1.x) return 2;
        if (gamepad1.b) return 3;
        if (gamepad1.left_bumper) return 4;
        if (gamepad1.right_bumper) return 5;
        return -1;
    }

    private void page2() {
        int want = heldDir();
        if (runDir < 0 && !stopping && want >= 0 && tracker.speed() < 2.0 && Math.abs(tracker.omega) < 0.2) {
            runDir = want;
            runT = 0;
            sumSpeed = 0;
            nSamples = 0;
        }
        if (runDir >= 0) {
            runT += dt;
            if (want != runDir || runT > TEST_RUN_S) {
                if (nSamples > 3) {
                    double pw = runDir < 4 ? TEST_POWER : TEST_YAW_POWER;
                    spp[runDir] = (sumSpeed / nSamples) / pw;
                }
                if (runDir < 4) {
                    stopping = true;
                    stopT = 0;
                    stopV0 = tracker.speed();
                    stopX = tracker.x;
                    stopY = tracker.y;
                }
                runDir = -1;
            } else {
                switch (runDir) {
                    case 0: cAx = TEST_POWER; break;
                    case 1: cAx = -TEST_POWER; break;
                    case 2: cLat = -TEST_POWER; break;
                    case 3: cLat = TEST_POWER; break;
                    case 4: cYaw = -TEST_YAW_POWER; break;
                    default: cYaw = TEST_YAW_POWER; break;
                }
                if (runT > TEST_SETTLE_S) {
                    sumSpeed += runDir < 2 ? Math.abs(tracker.fwdVel) : runDir < 4 ? Math.abs(tracker.leftVel) : Math.abs(tracker.omega);
                    nSamples++;
                }
            }
        }
        if (stopping) {
            stopT += dt;
            if (tracker.speed() < 2.0 || stopT > 1.5) {
                double d = Math.hypot(tracker.x - stopX, tracker.y - stopY);
                if (d > 1.0 && stopV0 > 10) decelAny = stopV0 * stopV0 / (2 * d);
                stopping = false;
            }
        }

        double a = avg(spp[0], spp[1]), l = avg(spp[2], spp[3]), w = avg(spp[4], spp[5]);
        L("Hold <b>Y</b> fwd, <b>A</b> back, <b>X</b> strafe L, <b>B</b> strafe R, <b>LB</b> spin CCW, <b>RB</b> spin CW.");
        L(f("Each run is %.1f s at %.1f power (needs ~6 ft of clear floor). Release = stop. Do each direction once or twice.", TEST_RUN_S, TEST_POWER));
        L(f("fwd %.1f  back %.1f  | left %.1f  right %.1f  (in/s per 1.0 power)", spp[0], spp[1], spp[2], spp[3]));
        L(f("ccw %.2f  cw %.2f  (rad/s per 1.0 yaw power)", spp[4], spp[5]));
        L(f("<b>AXIAL_SPEED_PER_POWER = %.1f</b>   <b>LATERAL = %.1f</b>   <b>ANGULAR = %.2f</b>", a, l, w));
        L(f("braking decel measured %.0f in/s&sup2;  ->  suggested <b>NAV_DECEL_INPS2 = %.0f</b>", decelAny, decelAny * 0.7));
        L(f("current: %.1f / %.1f / %.2f", OdomConfig.AXIAL_SPEED_PER_POWER, OdomConfig.LATERAL_SPEED_PER_POWER, OdomConfig.ANGULAR_SPEED_PER_POWER));
        L(runDir >= 0 ? "<font color='#FFE040'>RUNNING</font>" : stopping ? "measuring stop..." : "idle");
        if (applyReq) {
            if (a > 0) OdomConfig.AXIAL_SPEED_PER_POWER = a;
            if (l > 0) OdomConfig.LATERAL_SPEED_PER_POWER = l;
            if (w > 0) OdomConfig.ANGULAR_SPEED_PER_POWER = w;
            if (decelAny > 0) OdomConfig.NAV_DECEL_INPS2 = decelAny * 0.7;
            L("<font color='#40E040'>APPLIED</font>");
        }
    }

    private static double avg(double a, double b) {
        if (a > 0 && b > 0) return (a + b) / 2;
        return Math.max(a, b);
    }

    // =========================================================
    // PAGE 3  DRIVE ASSIST / DRIFT
    // =========================================================
    private void page3(boolean hitA, boolean hitX) {
        if (hitX) {
            if (assist.fallback) {
                assist.clearFallback();
                assist.enabled = true;
            } else {
                assist.enabled = !assist.enabled;
            }
        }
        if (hitA && !noiseRun) {
            noiseRun = true;
            noiseT = 0;
            maxF = maxL = maxW = 0;
            noiseDone = false;
        }
        if (noiseRun) {
            noiseT += dt;
            maxF = Math.max(maxF, Math.abs(tracker.fwdVel));
            maxL = Math.max(maxL, Math.abs(tracker.leftVel));
            maxW = Math.max(maxW, Math.abs(tracker.omega));
            if (noiseT > NOISE_S) {
                noiseRun = false;
                noiseDone = true;
            }
            L("<font color='#FFE040'>MEASURING NOISE - DON'T TOUCH THE ROBOT</font> " + f("%.1f s", NOISE_S - noiseT));
        } else {
            manualDrive();
            useAssist = true;
        }
        double noise = Math.max(maxF, maxL);
        L("Drive normally. With the sticks released, push/nudge the robot by hand: compensation should oppose it, never run away.");
        L("<b>A</b> = measure idle noise (robot completely still).  <b>X</b> = assist on/off / clear fallback. Tune COMP_* in OdomConfig live.");
        L(f("assist: %s%s   drift timer %.1f s %s", assist.fallback ? "FALLBACK (" + assist.fallbackText + ")" : assist.enabled ? "ON" : "OFF",
                assist.driftConfirmed ? " DRIFT" : "", assist.driftTimer, assist.driftAxis));
        L(f("axial   meas %.2f  comp %.2f", assist.measAx, assist.compAx));
        L(f("strafe  meas %.2f  comp %.2f", assist.measLat, assist.compLat));
        L(f("yaw     meas %.2f  comp %.2f", assist.measYaw, assist.compYaw));
        L(f("speed fwd %.1f  left %.1f in/s   omega %.2f rad/s", tracker.fwdVel, tracker.leftVel, tracker.omega));
        if (noiseDone) {
            double vdb = Math.max(0.5, 1.5 * noise), dth = Math.max(2.0, 3.0 * noise);
            double adb = Math.max(0.02, 1.5 * maxW), ath = Math.max(0.08, 3.0 * maxW);
            L(f("idle noise max %.2f in/s, %.3f rad/s", noise, maxW));
            L(f("suggested VEL_DEADBAND_INPS %.1f  DRIFT_SPEED_THRESH_INPS %.1f  ANG_DEADBAND %.3f  DRIFT_ANG_THRESH %.3f", vdb, dth, adb, ath));
            if (applyReq) {
                OdomConfig.VEL_DEADBAND_INPS = vdb;
                OdomConfig.DRIFT_SPEED_THRESH_INPS = dth;
                OdomConfig.ANG_DEADBAND_RADPS = adb;
                OdomConfig.DRIFT_ANG_THRESH_RADPS = ath;
                L("<font color='#40E040'>APPLIED</font>");
            }
        }
    }

    // =========================================================
    // PAGE 4  LIMELIGHT + TILT + SHOOT SPOT
    // =========================================================
    private void page4(boolean hitA, boolean hitX, boolean hitY, boolean hitLB, boolean hitRB) {
        manualDrive();
        if (hitY) {
            tiltTrack = !tiltTrack;
            if (!tiltTrack) servoPos = tilt.pos;
        }

        if (calState > 0) {
            calT += dt;
            if (!ll.valid) {
                calState = 0;
                calSlope = Double.NaN;
                L("<font color='#FF4040'>calibration aborted: target lost</font>");
            } else if (calState == 1 && calT > 0.8) {
                calState = 2; calT = 0; calSum = 0; calN = 0;
            } else if (calState == 2) {
                calSum += ll.ty; calN++;
                if (calT > 0.4) {
                    calTy1 = calSum / Math.max(1, calN);
                    calP1 = tilt.pos;
                    double p2 = calP1 + LL_CAL_STEP > 0.98 ? calP1 - LL_CAL_STEP : calP1 + LL_CAL_STEP;
                    tilt.hold(p2);
                    calState = 3; calT = 0;
                }
            } else if (calState == 3 && calT > 0.8) {
                calState = 4; calT = 0; calSum = 0; calN = 0;
            } else if (calState == 4) {
                calSum += ll.ty; calN++;
                if (calT > 0.4) {
                    double ty2 = calSum / Math.max(1, calN);
                    calSlope = (ty2 - calTy1) / (tilt.pos - calP1);
                    tilt.hold(calP1);
                    servoPos = calP1;
                    calState = 0;
                }
            }
        } else if (hitX && ll.valid) {
            calState = 1;
            calT = 0;
            tilt.hold(tilt.pos);
        }

        if (calState == 0) {
            if (tiltTrack) {
                tilt.update(ll.valid, ll.ty, false, now);
            } else {
                servoPos = OdomLib.clamp(servoPos + (gamepad1.right_trigger - gamepad1.left_trigger) * 0.25 * dt, 0, 1);
                tilt.hold(servoPos);
            }
        }
        if (hitLB) {
            OdomConfig.LL_SERVO_MIN = tilt.pos;
            L("LL_SERVO_MIN set live");
        }
        if (hitRB) {
            OdomConfig.LL_SERVO_MAX = tilt.pos;
            L("LL_SERVO_MAX set live");
        }

        if (hitA && ll.valid && ll.cluster >= 0 && ll.cluster < 4) {
            haveShot = true;
            shotCluster = ll.cluster;
            shotX = tracker.x; shotY = tracker.y; shotH = tracker.h;
            shotRange = ll.rangeIn; shotTx = ll.tx; shotTy = ll.ty; shotServo = tilt.pos;
        }

        L("<b>Right/left trigger</b> = servo up/down.  <b>Y</b> = tilt tracking " + (tiltTrack ? "<font color='#40E040'>ON</font>" : "off")
                + ".  <b>LB / RB</b> = save current servo as MIN / MAX (move it to each mechanical limit first).");
        L("<b>X</b> = measure ty-per-servo slope (target must be visible, robot still).  <b>A</b> = capture shooting spot.");
        L(ll.valid ? f("limelight: cluster <b>%s</b>  tx %.1f  ty %.1f  range %.1f in  (%.0f ms old)",
                ll.cluster >= 0 && ll.cluster < 4 ? OdomLib.Field.CLUSTER_NAMES[ll.cluster] : "?", ll.tx, ll.ty, ll.rangeIn, ll.stalenessMs)
                : "limelight: " + ll.note);
        L(f("servo %.3f  mode %s   MIN %.3f  MAX %.3f", tilt.pos, tilt.mode, OdomConfig.LL_SERVO_MIN, OdomConfig.LL_SERVO_MAX));
        if (calState > 0) L("<font color='#FFE040'>calibrating slope...</font>");
        if (!Double.isNaN(calSlope)) {
            L(f("slope: <b>LL_TY_DEG_PER_SERVO_UNIT = %.0f</b> (current %.0f)", calSlope, OdomConfig.LL_TY_DEG_PER_SERVO_UNIT));
            if (applyReq) {
                OdomConfig.LL_TY_DEG_PER_SERVO_UNIT = calSlope;
                L("<font color='#40E040'>slope APPLIED</font>");
            }
        }
        if (haveShot) {
            double[] cell = OdomLib.Field.cellCenter(shotCluster);
            double bearing = Math.atan2(cell[1] - shotY, cell[0] - shotX);
            double offDeg = Math.toDegrees(OdomLib.wrap(shotH - bearing));
            String n = OdomLib.Field.CLUSTER_NAMES[shotCluster].toUpperCase().replace(' ', '_');
            L(f("captured <b>%s</b> from (%.1f, %.1f)  range %.1f  tx %.1f  ty %.1f  servo %.3f", OdomLib.Field.CLUSTER_NAMES[shotCluster], shotX, shotY, shotRange, shotTx, shotTy, shotServo));
            L(f("SHOOT_%s_X = %.1f   SHOOT_%s_Y = %.1f   SHOOT_HEADING_OFFSET_DEG = %.0f   LL_SERVO_HOME = %.3f   LL_TY_TARGET_DEG = %.2f",
                    n, shotX, n, shotY, offDeg, shotServo, shotTy));
            L("(heading offset = how your robot faces relative to the cell when the shot is good; same for all four spots.)");
            if (applyReq) {
                switch (shotCluster) {
                    case 0: OdomConfig.SHOOT_RED_SCORING_X = shotX; OdomConfig.SHOOT_RED_SCORING_Y = shotY; break;
                    case 1: OdomConfig.SHOOT_RED_AUDIENCE_X = shotX; OdomConfig.SHOOT_RED_AUDIENCE_Y = shotY; break;
                    case 2: OdomConfig.SHOOT_BLUE_SCORING_X = shotX; OdomConfig.SHOOT_BLUE_SCORING_Y = shotY; break;
                    default: OdomConfig.SHOOT_BLUE_AUDIENCE_X = shotX; OdomConfig.SHOOT_BLUE_AUDIENCE_Y = shotY; break;
                }
                OdomConfig.SHOOT_HEADING_OFFSET_DEG = offDeg;
                OdomConfig.LL_SERVO_HOME = shotServo;
                OdomConfig.LL_TY_TARGET_DEG = shotTy;
                L("<font color='#40E040'>APPLIED</font>");
            }
        }
        if (!tracker.referenced) L("<font color='#FFA040'>pose not referenced: do a corner reset before capturing a spot</font>");
    }

    // =========================================================
    // PAGE 5  FLOWER DOCK
    // =========================================================
    private void page5(boolean hitA) {
        manualDrive();
        if (gamepad1.x) flowerPwr = OdomConfig.FLOWER_COLLECT_POWER;
        else if (gamepad1.y) flowerPwr = -OdomConfig.FLOWER_COLLECT_POWER;

        int fi = OdomLib.Targets.nearestFlower(tracker.x, tracker.y);
        double[] fp = OdomLib.Field.flowerPos(fi, OdomConfig.FLOWER_ALONG_IN);
        double[] n = OdomLib.Field.flowerNormal(fi);
        double rx = tracker.x - fp[0], ry = tracker.y - fp[1];
        double dist = rx * n[0] + ry * n[1];
        double tang = rx * (-n[1]) + ry * n[0];
        double facing = Math.atan2(-n[1], -n[0]);
        double sideDeg = Math.toDegrees(OdomLib.wrap(facing - tracker.h));

        if (hitA) {
            haveFlower = true;
            fDist = dist;
            fTang = tang;
            fSideDeg = sideDeg;
        }
        L("Do a corner reset, then park the robot BY HAND exactly where it should be to collect from a flower.");
        L("<b>A</b> = capture.  Hold <b>X</b> / <b>Y</b> = run the flower motor forward / reverse (time how long collecting needs).");
        L(f("nearest flower <b>%d</b>:  wall distance %.1f in   along-wall offset %.1f in   mechanism side %.0f&deg; from front", fi, dist, tang, sideDeg));
        if (haveFlower) {
            L(f("captured: <b>FLOWER_DOCK_DIST_IN = %.1f</b>   <b>FLOWER_TANGENT_OFFSET_IN = %.1f</b>   <b>FLOWER_SIDE_OFFSET_DEG = %.0f</b> (raw %.1f)",
                    fDist, fTang, Math.rint(fSideDeg / 90.0) * 90.0, fSideDeg));
            L("Pick a larger FLOWER_APPROACH_DIST_IN yourself (about dock + 17 in. keeps the lead-in clear of the wall).");
            if (applyReq) {
                OdomConfig.FLOWER_DOCK_DIST_IN = fDist;
                OdomConfig.FLOWER_TANGENT_OFFSET_IN = fTang;
                OdomConfig.FLOWER_SIDE_OFFSET_DEG = Math.rint(fSideDeg / 90.0) * 90.0;
                L("<font color='#40E040'>APPLIED</font>");
            }
        }
        if (!tracker.referenced) L("<font color='#FFA040'>pose not referenced: do a corner reset first</font>");
    }

    // =========================================================
    // PAGE 6  NAV TEST
    // =========================================================
    private OdomLib.Pose targetPose(int i) {
        if (i < 4) return OdomLib.Targets.flower(i, OdomConfig.FLOWER_APPROACH_DIST_IN);
        if (i < 8) return OdomLib.Targets.flower(i - 4, OdomConfig.FLOWER_DOCK_DIST_IN);
        return OdomLib.Targets.shoot(i - 8);
    }

    private void page6(boolean hitX, boolean hitY) {
        if (hitY) navIdx = (navIdx + 1) % TARGET_NAMES.length;
        if (hitX) navIdx = (navIdx + TARGET_NAMES.length - 1) % TARGET_NAMES.length;

        boolean go = gamepad1.right_bumper && tracker.ok();
        boolean stick = Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y) > OdomConfig.NAV_STICK_OVERRIDE
                || Math.abs(gamepad1.right_stick_x) > OdomConfig.NAV_STICK_OVERRIDE;
        OdomLib.Pose tp = targetPose(navIdx);

        if (go && !stick) {
            if (!navRunning) {
                boolean dock = navIdx >= 4 && navIdx < 8;
                follower.start(tracker.pose(), tp.x, tp.y, tp.h, !dock, dock ? OdomConfig.DOCK_SPEED_INPS : 0);
                navRunning = true;
                navT = 0;
                navResult = "";
            }
            navT += dt;
            boolean done = follower.update(tracker);
            assist.apply(tracker, follower.cmdAx, follower.cmdLat, follower.cmdYaw, false, dt);
            cAx = assist.out[0];
            cLat = assist.out[1];
            cYaw = assist.out[2];
            if (done || navT > OdomConfig.NAV_LEG_TIMEOUT_S) {
                navResult = f("%s in %.1f s: position error %.2f in, heading error %.1f&deg;",
                        done ? "ARRIVED" : "TIMED OUT", navT, Math.hypot(tp.x - tracker.x, tp.y - tracker.y), Math.toDegrees(OdomLib.wrap(tp.h - tracker.h)));
                navRunning = false;
                follower.clear();
                // wait for release before another run
                while (opModeIsActive() && gamepad1.right_bumper) {
                    stopMotors();
                    sleep(10);
                }
            }
        } else if (navRunning) {
            navRunning = false;
            follower.clear();
            navResult = "stopped after " + f("%.1f s", navT);
        }

        L("<b>X / Y</b> = previous / next target.  Hold <b>RIGHT BUMPER</b> = drive there. Release or push a stick = stop.");
        L(f("target: <b>%s</b>  (%.1f, %.1f, %.0f&deg;)", TARGET_NAMES[navIdx], tp.x, tp.y, Math.toDegrees(tp.h)));
        L(tracker.ok() ? f("distance %.1f in   heading error %.1f&deg;", Math.hypot(tp.x - tracker.x, tp.y - tracker.y), Math.toDegrees(OdomLib.wrap(tp.h - tracker.h)))
                : "<font color='#FFA040'>odometry not ready: corner reset first</font>");
        if (!navResult.isEmpty()) L("last run: <b>" + navResult + "</b>");
        L("Tune NAV_MAX_SPEED_INPS, NAV_DECEL_INPS2, NAV_HEADING_KP, POS_TOL_IN in OdomConfig and re-run; watch the green path on the dashboard.");
    }

    // =========================================================
    // OUTPUT
    // =========================================================
    private void show() {
        telemetry.addLine("<b>ODOM TUNER</b>  page " + PAGES[page] + "  <small>(dpad L/R)</small>");
        for (String s : lines) telemetry.addLine(s);
        telemetry.addLine("<small>" + (tracker.fault ? "<font color='#FF4040'>PINPOINT " + tracker.faultText + "</font>"
                : tracker.referenced ? "odom OK" : "<font color='#FFA040'>unreferenced</font>")
                + f("  x %.1f y %.1f h %.0f&deg;  %.0f in/s  %.0f Hz  | UP = apply, BACK = corner reset</small>",
                tracker.x, tracker.y, Math.toDegrees(tracker.h), tracker.speed(), 1.0 / dt));
        telemetry.update();

        if (now - lastPacket < 0.05) return;
        lastPacket = now;
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("page", PAGES[page]);
        packet.put("x", tracker.x);
        packet.put("y", tracker.y);
        packet.put("heading deg", Math.toDegrees(tracker.h));
        packet.put("fwd vel", tracker.fwdVel);
        packet.put("left vel", tracker.leftVel);
        packet.put("omega", tracker.omega);
        packet.put("odom", tracker.faultText + (tracker.referenced ? "" : " / unreferenced"));
        packet.put("pinpoint Hz", tracker.freqHz);
        Canvas c = packet.fieldOverlay();
        OdomLib.Overlay.field(c);
        OdomLib.Overlay.targets(c);
        if (page == 6 && navRunning) OdomLib.Overlay.path(c, tracker.pose(), follower.wps, follower.idx);
        if (page == 6) {
            OdomLib.Pose tp = targetPose(navIdx);
            c.setStroke("#FF9800");
            c.strokeCircle(tp.x, tp.y, 4);
        }
        OdomLib.Overlay.robot(c, tracker.pose(), tracker.ok() ? "#3F51B5" : "#F44336");
        dashboard.sendTelemetryPacket(packet);
    }
}