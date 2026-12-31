package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Disabled
@TeleOp
public class UseRobotLocationOpMode extends OpMode {

    RobotLocationPractice robotlocationPractice = new RobotLocationPractice(0);

    @Override
    public void init() {
        robotlocationPractice.setAngle(0);
    }

    @Override
    public void loop() {
        if (gamepad1.a) {
            robotlocationPractice.turnRobot(0.1);
        } else if (gamepad1.b) {
            robotlocationPractice.turnRobot(-0.1);
        }

        if (gamepad1.dpad_left) {
            robotlocationPractice.changeX(0.1);
        }
        else if (gamepad1.dpad_right) {
            robotlocationPractice.changeX(-0.1);
        }

        if (gamepad1.dpad_down) {
            robotlocationPractice.changeY(0.1);
        }
        else if (gamepad1.dpad_up) {
            robotlocationPractice.changeY(-0.1);
        }

            telemetry.addData("Heading", robotlocationPractice.getHeading());
            telemetry.addData("Angle", robotlocationPractice.getAngle());
            telemetry.addData("X value", robotlocationPractice.getX());
            telemetry.addData("Y value", robotlocationPractice.getY());


    }
}
/*

1. add a double get angle to your robotLocationPractice and display in your OpMode.
2. Inside your robotPractice class,
- create a double x
- double getX()
- void changeX(double changeAmount)
- setX(double x)
3. inside your op mode
- when right dpad pressed + 0.1 to x
- when right dpad pressed, -0.1 to x
- telemetry, display x value
4. do the same for dpad Y

*/
