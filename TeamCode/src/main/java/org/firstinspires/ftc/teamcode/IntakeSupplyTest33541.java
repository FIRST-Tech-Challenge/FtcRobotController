package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Team 33541 two-motor test for the intake + supply mechanism.
 *
 * The motors named "intake" and "supply" in the active robot configuration always get the
 * same power command, but "supply" is set to the opposite direction, so the two spin in
 * opposite (inverted) ways.
 *
 * Controls (gamepad1):
 *   Right trigger - run both motors IN  (power scales with how far you pull it)
 *   Left trigger  - run both motors OUT (reverse, to clear a jam)
 *   A             - toggle both motors on/off at the set speed
 *   Dpad up/down  - set speed +/- 10% (used by A)
 *   Left bumper   - hold to run only "intake" at the set speed
 *   Right bumper  - hold to run only "supply" at the set speed
 *   X             - flip which way "supply" spins relative to "intake" (if wiring is opposite)
 *   Y             - reset both encoders to 0
 */
@TeleOp(name = "33541: Intake + Supply Test", group = "33541")
public class IntakeSupplyTest33541 extends LinearOpMode {

    private static final String INTAKE_NAME = "intake";
    private static final String SUPPLY_NAME = "supply";

    @Override
    public void runOpMode() {
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        DcMotorEx supply = hardwareMap.get(DcMotorEx.class, SUPPLY_NAME);

        // Same command, opposite rotation.
        boolean supplyReversed = true;
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        supply.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotorEx m : new DcMotorEx[]{intake, supply}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        double setSpeed = 0.8;
        boolean running = false;
        boolean lastA = false, lastX = false, lastY = false, lastUp = false, lastDown = false;

        telemetry.addData("Motors", "\"%s\" + \"%s\" found - press START", INTAKE_NAME, SUPPLY_NAME);
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // --- Edge-triggered buttons ---
            if (gamepad1.a && !lastA) running = !running;
            lastA = gamepad1.a;

            if (gamepad1.dpad_up && !lastUp) setSpeed = Range.clip(setSpeed + 0.1, 0.1, 1.0);
            lastUp = gamepad1.dpad_up;
            if (gamepad1.dpad_down && !lastDown) setSpeed = Range.clip(setSpeed - 0.1, 0.1, 1.0);
            lastDown = gamepad1.dpad_down;

            if (gamepad1.x && !lastX) {
                supplyReversed = !supplyReversed;
                supply.setDirection(supplyReversed ? DcMotorSimple.Direction.REVERSE
                                                   : DcMotorSimple.Direction.FORWARD);
            }
            lastX = gamepad1.x;

            if (gamepad1.y && !lastY) {
                for (DcMotorEx m : new DcMotorEx[]{intake, supply}) {
                    m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                    m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                }
            }
            lastY = gamepad1.y;

            // --- Power selection (priority: triggers > bumpers > A toggle) ---
            double intakePower;
            double supplyPower;
            String mode;
            if (gamepad1.right_trigger > 0.05) {
                intakePower = supplyPower = gamepad1.right_trigger;
                running = false;
                mode = "IN (trigger)";
            } else if (gamepad1.left_trigger > 0.05) {
                intakePower = supplyPower = -gamepad1.left_trigger;
                running = false;
                mode = "OUT (trigger)";
            } else if (gamepad1.left_bumper || gamepad1.right_bumper) {
                intakePower = gamepad1.left_bumper ? setSpeed : 0;
                supplyPower = gamepad1.right_bumper ? setSpeed : 0;
                mode = "single motor";
            } else if (running) {
                intakePower = supplyPower = setSpeed;
                mode = "ON (A toggle)";
            } else {
                intakePower = supplyPower = 0;
                mode = "stopped";
            }

            intake.setPower(intakePower);
            supply.setPower(supplyPower);

            telemetry.addData("Controls", "RT=in  LT=out  A=on/off  Dpad=speed");
            telemetry.addData("", "LB=intake only  RB=supply only  X=flip supply  Y=zero enc");
            telemetry.addData("Mode", mode);
            telemetry.addData("Set speed", "%.0f%%", setSpeed * 100);
            telemetry.addData("Supply dir", supplyReversed ? "REVERSE (opposite of intake)"
                                                           : "FORWARD (same as intake)");
            addMotorTelemetry("Intake", intake, intakePower);
            addMotorTelemetry("Supply", supply, supplyPower);
            telemetry.update();
        }

        intake.setPower(0);
        supply.setPower(0);
    }

    private void addMotorTelemetry(String label, DcMotorEx motor, double power) {
        telemetry.addData(label, "pwr %.2f | enc %d | %.0f t/s | %.2f A",
                power,
                motor.getCurrentPosition(),
                motor.getVelocity(),
                motor.getCurrent(CurrentUnit.AMPS));
    }
}
