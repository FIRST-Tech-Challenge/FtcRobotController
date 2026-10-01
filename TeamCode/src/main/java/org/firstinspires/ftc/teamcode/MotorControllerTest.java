package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name="Motor Controller Test", group="Linear OpMode")
public class MotorControllerTest extends LinearOpMode {
    ElapsedTime runtime = new ElapsedTime();
    @Override
    public void runOpMode(){

        DcMotor LFDrive  = hardwareMap.get(DcMotor.class, "FLDrive");
        DcMotor LBDrive  = hardwareMap.get(DcMotor.class, "BLDrive");
        DcMotor RFDrive = hardwareMap.get(DcMotor.class, "FRDrive");
        DcMotor RBDrive = hardwareMap.get(DcMotor.class, "BRDrive");
        DcMotor Intake = hardwareMap.get(DcMotor.class,"Intake");

        LFDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        LBDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RFDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RBDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        RBDrive.setDirection(DcMotor.Direction.REVERSE);
        RFDrive.setDirection(DcMotor.Direction.REVERSE);
        LFDrive.setDirection(DcMotor.Direction.FORWARD);
        LBDrive.setDirection(DcMotor.Direction.FORWARD);

        Intake.setDirection(DcMotor.Direction.REVERSE);



        waitForStart();
        runtime.reset();
        while(opModeIsActive()){


            double max;

            double axial = 0;
            double lateral = 0;
            double yaw = 0;

             // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
             axial = -gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
             lateral = gamepad1.left_stick_x;
             yaw = -gamepad1.right_stick_x;

            // Combine the joystick requests for each axis-motion to determine each wheel's power.
            // Set up a variable for each drive wheel to save the power level for telemetry.
            double leftFrontPower  = axial + lateral + yaw;
            double rightFrontPower = axial - lateral - yaw;
            double leftBackPower   = axial - lateral + yaw;
            double rightBackPower  = axial + lateral - yaw;

            // Normalize the values so no wheel power exceeds 100%
            // This ensures that the robot maintains the desired motion.
            max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
            max = Math.max(max, Math.abs(leftBackPower));
            max = Math.max(max, Math.abs(rightBackPower));

            if (max > .75) {
                leftFrontPower  /= max;
                rightFrontPower /= max;
                leftBackPower   /= max;
                rightBackPower  /= max;
            }
            LFDrive.setPower(leftFrontPower);
            RFDrive.setPower(rightFrontPower);
            LBDrive.setPower(leftBackPower);
            RBDrive.setPower(rightBackPower);

            if(gamepad1.right_trigger > .9) {
                System.out.println("this happened");
            }
            if(gamepad1.right_bumper){
                System.out.println("this happened");
            }

            telemetry.addData("A pressed: ", gamepad1.a);
            telemetry.addData("B pressed: ", gamepad1.b);
            telemetry.addData("X pressed: ", gamepad1.x);
            telemetry.addData("Y pressed: ", gamepad1.y);
            telemetry.addData("RB pressed: ", gamepad1.right_bumper);
            telemetry.addData("LB pressed: ", gamepad1.left_bumper);
            telemetry.addData("RT pressed percent: %", gamepad1.right_trigger);
            telemetry.addData("LT pressed percent: %", gamepad1.left_trigger);
            if ((gamepad1.dpad_down || gamepad1.dpad_up)||(gamepad1.dpad_left || gamepad1.dpad_right)){
                if (gamepad1.dpad_right){telemetry.addData("Dpad right pressed","");}
                if (gamepad1.dpad_left){telemetry.addData("Dpad left pressed","");}
                if (gamepad1.dpad_up){telemetry.addData("Dpad up pressed","");}
                if (gamepad1.dpad_down){telemetry.addData("Dpad down pressed","");}
            }
            else{
                telemetry.addData("Dpad not pressed","");
            }

            telemetry.update();
        }
    }
}
