
package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Color Sensor Test")
public class ColorSensorTest extends OpMode {

    TestBenchColor bench = new TestBenchColor();

    @Override
    public void init() {
        bench.init(hardwareMap);
    }

    @Override
    public void loop() {

        bench.getDetectedColor(telemetry);

        telemetry.update();
    }
}
