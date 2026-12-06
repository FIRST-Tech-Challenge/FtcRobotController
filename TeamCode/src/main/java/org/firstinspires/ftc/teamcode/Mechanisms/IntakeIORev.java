package org.firstinspires.ftc.teamcode.Mechanisms;


import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * ============================================================================
 * REV HARDWARE IMPLEMENTATION (IntakeIORev)
 * ============================================================================
 *
 * WHAT THIS FILE DOES:
 * Translates Intake.java's generic power requests into REV Control Hub /
 * Expansion Hub motor commands.
 *
 * LIFECYCLE & MAINTENANCE GUIDE:
 * - KEEP THIS FILE if the intake and transfer motors are wired to a REV hub.
 * - REPLACE / ARCHIVE THIS FILE if the team migrates to another control system
 *   (e.g., Systemcore / WPILib):
 *     1. Create a new class (e.g., `IntakeIOSystemcore implements IntakeIO`).
 *     2. Update your OpMode setup line from `new Intake(new IntakeIORev(hardwareMap))`
 *        to `new Intake(new IntakeIOSystemcore())`.
 *     3. Delete or archive this file once REV hubs are no longer used.
 *
 * TROUBLESHOOTING WIRING & MECHANICAL CHANGES:
 * If the intake or transfer doesn't spin or spits game pieces out instead of
 * pulling them in, check the lines marked [HARDWARE CHECK] below.
 * ============================================================================
 */
public class IntakeIORev implements IntakeIO {
    private final DcMotor intakeMotor;
    private final DcMotorEx transferMotor;

    public IntakeIORev (HardwareMap hardwareMap) {
        // [HARDWARE CHECK 1]: Device names MUST match the Driver Station config file exactly.
        intakeMotor = hardwareMap.get(DcMotor.class, "intake");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");

        // [HARDWARE CHECK 2]: Flip between FORWARD and REVERSE if either roller
        // spins the wrong direction when collecting game pieces.
        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        transferMotor.setDirection(DcMotor.Direction.FORWARD);

        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void setIntakePower(double power) {
        intakeMotor.setPower(power);
    }

    @Override
    public void setTransferPower(double power) {
        transferMotor.setPower(power);
    }
}
