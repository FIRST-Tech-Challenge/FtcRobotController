package org.firstinspires.ftc.teamcode.Mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;


/**
 * REV HARDWARE IMPLEMENTATION (ShooterIORev)
 *
 * WHAT THIS FILE DOES:
 * This is the physical wiring translator for REV Control Hubs / Expansion Hubs.
 * It implements ShooterIO, translating Shooter.java's generic requests into
 * REV-specific commands (DcMotorEx, HardwareMap, VoltageSensor).
 *
 * LIFECYCLE & MAINTENANCE GUIDE:
 * - KEEP THIS FILE if the robot's shooter motor is wired to a REV Control Hub
 *   or REV Expansion Hub.
 * - REPLACE / ARCHIVE THIS FILE if the team migrates the shooter to a different
 *   control system (e.g., Systemcore / WPILib):
 *     1. Create a new class (e.g., `ShooterIOSystemcore implements ShooterIO`).
 *     2. Fill in the required ShooterIO methods using the new system's motor/sensor APIs.
 *     3. Update the OpMode setup line from `new Shooter(new ShooterIORev(hardwareMap))`
 *        to `new Shooter(new ShooterIOSystemcore())`.
 *     4. Delete or archive this ShooterIORev.java file once REV hubs are no longer used.
 *
 * TROUBLESHOOTING WIRING & MECHANICAL CHANGES:
 * If the shooter fails to spin, spins backward, or reads 0 RPM after a robot
 * rebuild or rewiring, inspect the lines marked [HARDWARE CHECK] below.
 * ============================================================================
 */
public class ShooterIORev implements ShooterIO {
    private final DcMotorEx shooterMotor;
    private final VoltageSensor batteryVoltageSensor;

    // [HARDWARE CHECK 1]: Encoder ticks per revolution of the motor shaft.
    // 28.0 is standard for a bare goBILDA 5203 / REV HD Hex motor without a gearbox.
    // If you swap to a geared motor, update this number or RPM readings will be wrong.
    private static final double COUNTS_PER_REV = 28.0;

    public ShooterIORev (HardwareMap hardwareMap) {
        // [HARDWARE CHECK 2]: Device name MUST match the Driver Station config file exactly.
        // If the app crashes on Init with "Unable to find hardware device with name shooter",
        // check the Robot Configuration on the Driver Station.
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter");

        // [HARDWARE CHECK 3]: We use RUN_WITHOUT_ENCODER because Shooter.java runs its own
        // custom PID + Feedforward loop, while still reading the encoder cable for velocity.
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // FLOAT lets the  flywheel coast down smoothly instead of slamming the gearbox
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // [HARDWARE CHECK 4]: If the flywheel spins backward (shooting balls into the robot
        // instead of out), change FORWARD to REVERSE here (or swap the motor power wires).
        shooterMotor.setDirection(DcMotor.Direction.FORWARD);

        // Safely grab the Control Hub's internal voltage sensor
        if (!hardwareMap.voltageSensor.entrySet().isEmpty()) {
            batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();
        } else {
            batteryVoltageSensor = null;
        }
    }

    @Override
    public void setMotorPower(double power) {
        shooterMotor.setPower(power);
    }

    @Override
    public double getCurrentRPM() {

        // [HARDWARE CHECK 5]: getVelocity() returns ticks per second.
        // If the motor spins fast but telemetry shows 0.0 RPM, the 4-pin encoder wire
        // is unplugged, loose, or plugged into the wrong port!
        return (shooterMotor.getVelocity() / COUNTS_PER_REV) * 60.0;
    }

    @Override
    public double getBatteryVoltage() {
        return batteryVoltageSensor != null ? batteryVoltageSensor.getVoltage() : 0.0;
    }
}
