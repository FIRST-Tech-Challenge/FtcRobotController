package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import com.qualcomm.hardware.limelightvision.LLResult;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.IMU;


@TeleOp(name = "AprilTag2", group = "TeleOp")

public class AprilTag2 extends LinearOpMode {

	private Limelight3A limelight;

	@Override
	public void runOpMode() throws InterruptedException
	{
		limelight = hardwareMap.get(Limelight3A.class, "limelight");
		

		telemetry.setMsTransmissionInterval(11);

		limelight.pipelineSwitch(0);

		/*
		 * Starts polling for data.
		 */
		waitForStart();

		limelight.start();

		while (opModeIsActive()) {
			LLResult result = limelight.getLatestResult();
			if (result != null) {
				if (result.isValid()) {
					Pose3D botpose = result.getBotpose();
					telemetry.addData("tx", result.getTx());
					telemetry.addData("ty", result.getTy());
					telemetry.addData("Botpose", botpose.toString());
				}
			}
		}
	}
}