package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Team 33541 mecanum drivetrain.
 *
 * Hardware names must match the active robot configuration on the Control Hub:
 *   LF = left front, LB = left back, RF = right front, RB = right back.
 *
 * If the robot drives backward when you push the stick forward, flip ALL FOUR directions.
 * If it spins in place instead of driving straight, flip only one side (left or right).
 * The old wheel-test OpMode (DriveTeleOp33541, in git commit 898a052) checks each wheel alone.
 */
public class MecanumDrive {

    // ---- Configuration names (must match the Driver Station robot configuration) ----
    public static final String LEFT_FRONT  = "LF";
    public static final String LEFT_BACK   = "LB";
    public static final String RIGHT_FRONT = "RF";
    public static final String RIGHT_BACK  = "RB";

    // ---- Motor directions: positive power should spin every wheel "forward" ----
    private static final DcMotorSimple.Direction LEFT_DIRECTION  = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction RIGHT_DIRECTION = DcMotorSimple.Direction.REVERSE;

    public final DcMotor leftFront;
    public final DcMotor leftBack;
    public final DcMotor rightFront;
    public final DcMotor rightBack;

    public MecanumDrive(HardwareMap hardwareMap) {
        leftFront  = hardwareMap.get(DcMotor.class, LEFT_FRONT);
        leftBack   = hardwareMap.get(DcMotor.class, LEFT_BACK);
        rightFront = hardwareMap.get(DcMotor.class, RIGHT_FRONT);
        rightBack  = hardwareMap.get(DcMotor.class, RIGHT_BACK);

        leftFront.setDirection(LEFT_DIRECTION);
        leftBack.setDirection(LEFT_DIRECTION);
        rightFront.setDirection(RIGHT_DIRECTION);
        rightBack.setDirection(RIGHT_DIRECTION);

        for (DcMotor m : new DcMotor[]{leftFront, leftBack, rightFront, rightBack}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    /**
     * Robot-centric mecanum drive.
     *
     * @param forward +1 = full speed forward, -1 = full speed backward
     * @param strafe  +1 = full speed right,   -1 = full speed left
     * @param turn    +1 = turn clockwise,     -1 = turn counter-clockwise
     */
    public void drive(double forward, double strafe, double turn) {
        double lf = forward + strafe + turn;
        double lb = forward - strafe + turn;
        double rf = forward - strafe - turn;
        double rb = forward + strafe - turn;

        // Scale down so no wheel exceeds 100% while keeping the ratio between wheels.
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(lf), Math.abs(lb)),
                                            Math.max(Math.abs(rf), Math.abs(rb))));

        setPowers(lf / max, lb / max, rf / max, rb / max);
    }

    public void setPowers(double lf, double lb, double rf, double rb) {
        leftFront.setPower(lf);
        leftBack.setPower(lb);
        rightFront.setPower(rf);
        rightBack.setPower(rb);
    }

    public void stop() {
        setPowers(0, 0, 0, 0);
    }
}
