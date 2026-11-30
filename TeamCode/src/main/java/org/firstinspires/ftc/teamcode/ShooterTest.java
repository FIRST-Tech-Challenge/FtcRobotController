package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import java.util.ArrayList;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import android.util.Log;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Shooter Test", group = "AAFirst Group")

public class ShooterTest extends LinearOpMode {
	public DcMotorEx flywheel1 = null;
	public DcMotorEx flywheel2 = null;
	
	@Override
	public void runOpMode() throws InterruptedException {
		
		flywheel1 = hardwareMap.get(DcMotorEx.class, "flywheel1");
		flywheel1.setDirection(DcMotor.Direction.FORWARD);
		flywheel1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
		
		flywheel2 = hardwareMap.get(DcMotorEx.class, "flywheel2");
		flywheel2.setDirection(DcMotor.Direction.REVERSE);
		flywheel2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
		
		waitForStart();		
		
		double targetSpeed = 0;
		
		flywheel1.setPower(targetSpeed);
		flywheel2.setPower(targetSpeed);

		while (opModeIsActive()) {
			if (gamepad1.dpadDownWasPressed()) {

			}
			if (gamepad1.dpadUpWasPressed()) {

			}
		
		
			if (gamepad1.dpadRightWasPressed()) {
				targetSpeed += 0.025;
			}
		
			if (gamepad1.dpadLeftWasPressed()) {
				targetSpeed -= 0.025;
			}
			flywheel1.setPower(targetSpeed);
			flywheel2.setPower(targetSpeed);
			telemetry.addData("Target speed: ", targetSpeed);
		  telemetry.update();

		}
		flywheel1.setPower(0.0);
		flywheel2.setPower(0.0);
	}
}	

