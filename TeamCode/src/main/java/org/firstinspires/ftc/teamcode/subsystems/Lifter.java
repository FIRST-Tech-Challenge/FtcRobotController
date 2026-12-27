package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.CRServo;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.teamcode.hardware.LimitSwitch;

public class Lifter extends SubsystemBase {
    private final CRServo lifter;
    private final ServoEx gate;

    private GatePosition gatePosition = GatePosition.CLOSE;
    private final LimitSwitch top;
    private final LimitSwitch bottom;

    public enum GatePosition {
        OPEN(0.9),
        CLOSE(0.5),
        DOWN(0.1);

        final double pos;

        GatePosition(double pos) {
            this.pos = pos;
        }
    }

    public Lifter(HardwareMap hardwareMap, String lifterName, String gateName, String topSensorName, String bottomSensorName) {
        this.lifter = new CRServo(hardwareMap, lifterName);
        this.lifter.setInverted(false);

        this.gate = new ServoEx(hardwareMap, gateName);
        this.gate.setInverted(false);

        this.top = new LimitSwitch(hardwareMap, topSensorName);
        this.bottom = new LimitSwitch(hardwareMap, bottomSensorName);
    }

    public void raise() {
        this.lifter.set(1);
    }

    public void lower() {
        this.lifter.set(0);
    }

    private void setGate(GatePosition position) {
        this.gate.set(position.pos);
        this.gatePosition = position;
    }

    public void openGate() {
        setGate(GatePosition.OPEN);
    }

    public void closeGate() {
        setGate(GatePosition.CLOSE);
    }

    public void downGate() {
        setGate(GatePosition.DOWN);
    }

    public GatePosition getGatePosition() {
        return gatePosition;
    }

    public double getLifterPower() {
        return this.lifter.getRawPower();
    }

    public boolean[] getLimitSwitches() {
        return new boolean[]{bottom.isPressed(), top.isPressed()};
    }
}
