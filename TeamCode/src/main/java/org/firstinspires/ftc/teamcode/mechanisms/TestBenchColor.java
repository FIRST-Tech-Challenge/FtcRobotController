
package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.DistanceSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class TestBenchColor {

    private NormalizedColorSensor colorSensor;
    private DistanceSensor distanceSensor;

    public enum DetectedColor {
        RED,
        BLUE,
        YELLOW,
        UNKNOWN
    }

    public void init(HardwareMap hwMap) {

        colorSensor = hwMap.get(
                NormalizedColorSensor.class,
                "sensor_color_distance"
        );

        distanceSensor = hwMap.get(
                DistanceSensor.class,
                "sensor_color_distance"
        );

        colorSensor.setGain(7);
    }

    public DetectedColor getDetectedColor(Telemetry telemetry) {

        double distance = distanceSensor.getDistance(DistanceUnit.CM);

        NormalizedRGBA colors = colorSensor.getNormalizedColors();

        double red = colors.red;
        double green = colors.green;
        double blue = colors.blue;

        double total = red + green + blue;

        if (total <= 0) {
            return DetectedColor.UNKNOWN;
        }

        // Normalize RGB proportions
        double normRed = red / total;
        double normGreen = green / total;
        double normBlue = blue / total;

        telemetry.addData("Distance (cm)", distance);
        telemetry.addData("Distance (in)", distance / 2.54);

        telemetry.addData("Red", normRed);
        telemetry.addData("Green", normGreen);
        telemetry.addData("Blue", normBlue);

        DetectedColor detected;

        // RED
        if (normRed > 0.55 &&
                normGreen < 0.30 &&
                normBlue < 0.30) {

            detected = DetectedColor.RED;

            // YELLOW
        } else if (normRed > 0.30 &&
                normGreen > 0.30 &&
                normBlue < 0.30 &&
                Math.abs(normRed - normGreen) < 0.30) {
            detected = DetectedColor.YELLOW;

            // BLUE
        } else if (normBlue > 0.45 &&
                normRed < 0.30 &&
                normGreen < 0.40) {

            detected = DetectedColor.BLUE;

        } else {
            detected = DetectedColor.UNKNOWN;
        }

        telemetry.addData("Detected Color", detected);

        return detected;
    }
}
