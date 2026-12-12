package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/*
 * ODOMETRY TEST (added 2026-12-12, based on FIRST's "SensorGoBildaPinpoint" sample)
 *
 * Checks that the goBILDA Pinpoint odometry computer and both pods work.
 * It does NOT drive the robot. Push the robot by hand and watch the Driver Hub.
 *
 * Setup: in Configure Robot, add "goBILDA Pinpoint Odometry Computer" on the I2C port
 * it is plugged into, and name it "pinpoint" (the name "odo" also works).
 *
 * What "working" looks like:
 *   Status          READY
 *   Push forward    X goes UP   (if it goes down, flip the X direction below)
 *   Push left       Y goes UP   (if it goes down, flip the Y direction below)
 *   Turn CCW        Heading goes UP
 * Press A on gamepad 1 to reset the position to 0, 0, 0.
 */
@TeleOp(name = "Test: Pinpoint Odometry", group = "Test")
public class PinpointTest extends OpMode {

    GoBildaPinpointDriver pinpoint;

    // Change FORWARD to REVERSED here if a pod counts the wrong way.
    GoBildaPinpointDriver.EncoderDirection xDirection = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    GoBildaPinpointDriver.EncoderDirection yDirection = GoBildaPinpointDriver.EncoderDirection.FORWARD;

    @Override
    public void init() {
        // Accept either configuration name, so this works with Du's "odo" or the sample's "pinpoint".
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");
        if (pinpoint == null) {
            pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "odo");
        }
        if (pinpoint == null) {
            telemetry.addLine("NO PINPOINT FOUND IN THE CONFIGURATION.");
            telemetry.addLine("Add 'goBILDA Pinpoint Odometry Computer' on its I2C port, named 'pinpoint'.");
            return;
        }

        // Pod positions from the robot's center. These are goBILDA's EXAMPLE numbers, not ours yet.
        // They don't matter for this test; measure ours before using odometry in autonomous.
        pinpoint.setOffsets(-84.0, -168.0, DistanceUnit.MM);

        // Use goBILDA_SWINGARM_POD instead if our pods are the swing-arm type.
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        pinpoint.setEncoderDirections(xDirection, yDirection);

        // Robot must be still while this runs: resets position to 0,0,0 and calibrates the gyro.
        pinpoint.resetPosAndIMU();

        telemetry.addLine("Pinpoint found. Keep the robot still, then press START.");
    }

    @Override
    public void loop() {
        if (pinpoint == null) {
            telemetry.addLine("NO PINPOINT FOUND. Check the configuration name ('pinpoint').");
            return;
        }

        if (gamepad1.a) {
            pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
        }

        pinpoint.update();
        Pose2D pose = pinpoint.getPosition();

        telemetry.addLine("Push the robot by hand. Press A to reset to 0.");
        telemetry.addData("Status", pinpoint.getDeviceStatus());
        telemetry.addData("X (in)  forward = up", "%.1f", pose.getX(DistanceUnit.INCH));
        telemetry.addData("Y (in)  left = up", "%.1f", pose.getY(DistanceUnit.INCH));
        telemetry.addData("Heading (deg)  CCW = up", "%.1f", pose.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Raw X pod count", pinpoint.getEncoderX());
        telemetry.addData("Raw Y pod count", pinpoint.getEncoderY());
    }
}
