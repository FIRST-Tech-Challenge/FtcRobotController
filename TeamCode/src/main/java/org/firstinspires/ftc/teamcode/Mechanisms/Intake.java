package org.firstinspires.ftc.teamcode.Mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {

    private final IntakeIO io;

    // Transfer speed (RPM) when pushing game pieces into the shooter or running alone.
    private static final double TRANSFER_FEED_POWER = 0.5;

    // Power (-1.0 to 1.0) sent to the front intake roller when pulling game pieces in.
    private static final double INTAKE_COLLECT_POWER = 1.0;

    public Intake(IntakeIO io) {
        this.io = io;
        stop();
    }

    /**
     * Runs the intake/transfer priority state machine once per TeleOp loop:
     *   1. Eject (Highest Priority): Reverses both rollers to clear jams.
     *   2. Feed & Intake: Runs intake forward, and feeds transfer ONLY when `canFeedShooter`
     *      is true (so pieces wait safely until the flywheel reaches target RPM).
     *   3. Intake Only: Collects pieces into storage while holding transfer stopped.
     *   4. Idle: Stops both motors.
     */
    public void update(
            boolean intakeOnly,
            boolean bothButton,
            boolean ejectButton,
            boolean canFeedShooter
    ) {
        if (ejectButton) {
            io.setIntakePower(-INTAKE_COLLECT_POWER);
            io.setTransferPower(-TRANSFER_FEED_POWER);
        } else if (bothButton) {
            io.setIntakePower(INTAKE_COLLECT_POWER);
            //  condition ? value_if_true : value_if_false
            io.setTransferPower(canFeedShooter ? TRANSFER_FEED_POWER : 0.0);
        } else if (intakeOnly) {
            io.setIntakePower(INTAKE_COLLECT_POWER);
            io.setTransferPower(0.0);
        } else {
            stop();
        }
    }

    public void stop() {
        io.setIntakePower(0.0);
        io.setTransferPower(0.0);
    }
}
