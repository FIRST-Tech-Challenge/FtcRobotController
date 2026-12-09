package org.firstinspires.ftc.teamcode.aim;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import static org.firstinspires.ftc.teamcode.aim.AimConfig.*;

/**
 * Transfer motor + gate servo + BackTransfer servo.
 *
 * The transfer runs whenever the driver wants to shoot. The gate decides whether a ball actually
 * reaches the flywheel. The BackTransfer servo always moves with the gate: while the gate is
 * closed it presses its wheel on the waiting ball so the ball spins in place instead of stalling
 * the transfer; when the gate opens it moves to its FIRE position.
 */
public class Feeder {

    private final DcMotor transfer;
    private final Servo gate, backTransfer;

    public Feeder(HardwareMap hw) {
        transfer = hw.get(DcMotor.class, TRANSFER_MOTOR);
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        gate = hw.get(Servo.class, GATE_SERVO);
        backTransfer = hw.get(Servo.class, BACK_TRANSFER_SERVO);
        transfer.setPower(0);
        // Servos are not commanded here, so they stay limp until the first set(): they can't
        // slam into a stop at INIT while the positions in AimConfig are still placeholders.
    }

    /** Transfer only; leaves the servos where they are. */
    public void setTransferPower(double power) {
        transfer.setPower(power);
    }

    /**
     * @param runTransfer run the transfer motor (driver is holding the shoot trigger)
     * @param fire        open the gate (and move BackTransfer with it) to let a ball into the flywheel
     */
    public void set(boolean runTransfer, boolean fire) {
        transfer.setPower(runTransfer ? TRANSFER_POWER : 0);
        gate.setPosition(fire ? GATE_OPEN : GATE_CLOSED);
        backTransfer.setPosition(fire ? BACK_TRANSFER_FIRE : BACK_TRANSFER_HOLD);
    }

    /**
     * @param transferPower transfer motor power: + = intake / toward the flywheel, - = reverse
     * @param fire          open the gate (and move BackTransfer with it) to let a ball into the flywheel
     */
    public void set(double transferPower, boolean fire) {
        transfer.setPower(ShotModel.clamp(transferPower, -1, 1));
        gate.setPosition(fire ? GATE_OPEN : GATE_CLOSED);
        backTransfer.setPosition(fire ? BACK_TRANSFER_FIRE : BACK_TRANSFER_HOLD);
    }

    /** Direct servo positions, for calibration in Aim Tuner. */
    public void setRaw(double transferPower, double gatePos, double backTransferPos) {
        transfer.setPower(transferPower);
        gate.setPosition(gatePos);
        backTransfer.setPosition(backTransferPos);
    }

    public void stop() {
        set(false, false);
    }
}
