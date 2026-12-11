package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.andymark.AndyMarkColorSensor;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Team 33541 test for the AndyMark Proximity & Color Sensor, named "color" in the active
 * robot configuration (device type "AndyMark Proximity & Color Sensor").
 *
 * Shows the three color channels (red, green, blue) on the Driver Station, plus each one's
 * share of the total, which channel is strongest, brightness (alpha), distance, and the
 * SDK's own color guess.
 *
 * Controls (gamepad1):
 *   A             - turn the sensor's LED on/off
 *   Dpad up/down  - raise/lower the color gain (higher = brighter readings)
 */
@TeleOp(name = "33541: Color Sensor Test", group = "33541")
public class ColorSensorTest33541 extends LinearOpMode {

    private static final String SENSOR_NAME = "color";
    private static final float GAIN_STEP = 1.0f;
    private static final float GAIN_MIN = 1.0f;
    private static final float GAIN_MAX = 50.0f;

    @Override
    public void runOpMode() {
        AndyMarkColorSensor sensor = hardwareMap.get(AndyMarkColorSensor.class, SENSOR_NAME);

        boolean ledOn = true;
        sensor.enableLed(ledOn);
        float gain = sensor.getGain();

        boolean lastA = false, lastUp = false, lastDown = false;

        telemetry.addData("Sensor", "\"%s\" found - press START", SENSOR_NAME);
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a && !lastA) {
                ledOn = !ledOn;
                sensor.enableLed(ledOn);
            }
            lastA = gamepad1.a;

            if (gamepad1.dpad_up && !lastUp) {
                gain = Range.clip(gain + GAIN_STEP, GAIN_MIN, GAIN_MAX);
                sensor.setGain(gain);
            }
            lastUp = gamepad1.dpad_up;
            if (gamepad1.dpad_down && !lastDown) {
                gain = Range.clip(gain - GAIN_STEP, GAIN_MIN, GAIN_MAX);
                sensor.setGain(gain);
            }
            lastDown = gamepad1.dpad_down;

            int red = sensor.red();
            int green = sensor.green();
            int blue = sensor.blue();
            int total = red + green + blue;

            String strongest;
            if (total == 0) {
                strongest = "none";
            } else if (red >= green && red >= blue) {
                strongest = "RED";
            } else if (green >= blue) {
                strongest = "GREEN";
            } else {
                strongest = "BLUE";
            }

            telemetry.addData("Controls", "A=LED on/off  Dpad U/D=gain");
            telemetry.addLine();
            telemetry.addData("Red", "%5d  (%3.0f%%)", red, percent(red, total));
            telemetry.addData("Green", "%5d  (%3.0f%%)", green, percent(green, total));
            telemetry.addData("Blue", "%5d  (%3.0f%%)", blue, percent(blue, total));
            telemetry.addData("Strongest", strongest);
            telemetry.addLine();
            telemetry.addData("Brightness (alpha)", sensor.alpha());
            telemetry.addData("Distance", "%.1f cm", sensor.getDistance(DistanceUnit.CM));
            telemetry.addData("SDK color guess", sensor.classifyColor());
            telemetry.addData("LED", ledOn ? "ON" : "OFF");
            telemetry.addData("Gain", "%.0f", gain);
            telemetry.update();
        }

        sensor.enableLed(false);
    }

    private static double percent(int part, int total) {
        return total == 0 ? 0 : 100.0 * part / total;
    }
}
