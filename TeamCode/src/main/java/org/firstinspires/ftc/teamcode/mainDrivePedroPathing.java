package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.JavaUtil;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name="mainDrive", group="mainDrive")
public class mainDrivePedroPathing extends LinearOpMode {
    private DcMotor intake;
    private Follower follower;
    private DcMotorEx spinner;
    private ServoImplEx launcherBackplate, flower0, flower1;
    private CRServoImplEx transfer0, transfer1, transfer2, launcher0, launcher1;
    private RevColorSensorV3 color0, color1;

    private final PoseFactory p = PoseFactory.degrees();

    private autoFire autoFirer;
    // Change to RED when we're on the red alliance
    private final autoFire.Color allianceColor = autoFire.Color.BLUE;

    @Override
    public void runOpMode(){
        spinner = hardwareMap.get(DcMotorEx.class, "spinner");
        intake = hardwareMap.get(DcMotor.class, "intake");
        spinner.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotor.Direction.FORWARD);
        spinner.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        launcherBackplate = hardwareMap.get(ServoImplEx.class, "launcher");
        flower0 = hardwareMap.get(ServoImplEx.class, "flower0");
        flower1 = hardwareMap.get(ServoImplEx.class, "flower1");
        launcherBackplate.setPwmRange(new PwmControl.PwmRange(500, 2500));
        flower0.setPwmRange(new PwmControl.PwmRange(500,2500));
        flower1.setPwmRange(new PwmControl.PwmRange(500,2500));
        
        transfer0 = hardwareMap.get(CRServoImplEx.class,"transfer0");
        transfer1 = hardwareMap.get(CRServoImplEx.class,"transfer1");
        transfer2 = hardwareMap.get(CRServoImplEx.class,"transfer2");
        launcher0 = hardwareMap.get(CRServoImplEx.class,"launcher0");
        launcher1 = hardwareMap.get(CRServoImplEx.class,"launcher1");
        transfer0.setPwmRange(new PwmControl.PwmRange(500, 2500));
        transfer1.setPwmRange(new PwmControl.PwmRange(500, 2500));
        transfer2.setPwmRange(new PwmControl.PwmRange(500, 2500));
        launcher0.setPwmRange(new PwmControl.PwmRange(500, 2500));
        launcher1.setPwmRange(new PwmControl.PwmRange(500, 2500));

        color0 = hardwareMap.get(RevColorSensorV3.class, "color0");
        color1 = hardwareMap.get(RevColorSensorV3.class, "color1");

        double spinnerP = 18, spinnerI = 0, spinnerD = 0, spinnerF = 14;
        PIDFCoefficients pidfSpinner = new PIDFCoefficients(spinnerP, spinnerI, spinnerD, spinnerF);
        spinner.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfSpinner);

        double scale=0.8; // for the movement of the robot
        follower = Constants.create(hardwareMap);
        autoFirer = new autoFire(follower);

        int powerLevel = 0;
        double spinnerTimer = 0;

        double[] spinnerPower = {0, 2900, 3000, 3300, 3600, 3900, 4200};

        double launchPollen = 0.53, launchNectar = 0.1, flowerPickup0Up=0, flowerPickUp1Up=0.98, flowerPickup0Down=0.28, flowerPickUp1Down=0.7;

        double pollenHueLow=80, pollenHueHigh=110, redNectarHueLow=15, redNectarHueHigh=30, blueNectarHueLow=220, blueNectarHueHigh=250;
        double hue0, hue1, distance0, distance1;

        NormalizedRGBA colors0, colors1;

        boolean nectarLaunch=false, pass=true, override=false;

        follower.setPose(p.of(12.8745, 118.2816, 0));

        telemetry.addData("Status", "Initialized");
        telemetry.update();
        waitForStart();

        launcherBackplate.setPosition(launchPollen);
        flower0.setPosition(flowerPickup0Up);
        flower1.setPosition(flowerPickUp1Up);

        while(opModeIsActive()){
            colors0 = color0.getNormalizedColors();
            colors1 = color1.getNormalizedColors();
            hue0 = JavaUtil.colorToHue(colors0.toColor());
            hue1 = JavaUtil.colorToHue(colors1.toColor());
            distance0 = color0.getDistance(DistanceUnit.CM);
            distance1 = color1.getDistance(DistanceUnit.CM);

            override = this.gamepad2.y;

            if(this.gamepad1.rightBumperWasPressed()){
                Scheduler.schedule(sequential(follow(follower,
                        line(follower.pose(), p.of(39.239, 22.5415, 59)).linear(follower.pose(), p.of(39.239, 22.5415, 59)))));
            } else if(this.gamepad1.leftBumperWasPressed()){
                Scheduler.schedule(sequential(follow(follower,
                        line(follower.pose(), p.of(39.239, 118.5415, -59)).linear(follower.pose(), p.of(39.239, 118.5415, -59)))));
            } else if (this.gamepad1.bWasPressed()){
                follower.setPose(p.of(10.5, 10.5, 90));
            } else if (this.gamepad1.xWasPressed()){
                autoFirer.fireSequence(allianceColor);
            } else if (this.gamepad1.right_bumper || this.gamepad1.left_bumper || this.gamepad1.b || this.gamepad1.x) {
                //intentionally empty
            } else {
                ManualDrive.driveOrHold(follower,-gamepad1.left_stick_y*scale, -gamepad1.left_stick_x*scale, -gamepad1.right_stick_x*scale);
            }

            if(this.gamepad2.left_trigger_pressed){
                //intake
                transfer0.setPower(this.gamepad2.left_trigger);
                transfer1.setPower(this.gamepad2.left_trigger);
                transfer2.setPower(this.gamepad2.left_trigger);
                intake.setPower(this.gamepad2.left_trigger);
            } else if (this.gamepad2.right_trigger_pressed) {
                //launch
                transfer0.setPower(this.gamepad2.right_trigger);
                transfer1.setPower(this.gamepad2.right_trigger);
                transfer2.setPower(this.gamepad2.right_trigger);
            } else {
                transfer0.setPower(0);
                transfer1.setPower(0);
                transfer2.setPower(0);
            }

            if (intake.getPower()>0) {
                //must be opposite of before, used to prevent launch during intake
                launcher0.setPower(1);
                launcher1.setPower(-1);
                override=false;
                pass=false;
            } else if (intake.getPower()<=0 && launcher0.getPower()>0.9){
                launcher0.setPower(0);
                launcher1.setPower(0);
            } else if (powerLevel==0 && launcher0.getPower()<0.9){
                pass=false;
                override=false;
            } else if(nectarLaunch && !override){
                if(hue0>=pollenHueLow && hue0<=pollenHueHigh && distance0<=2.0){
                    pass=false;
                } else if(hue1>=pollenHueLow && hue1<=pollenHueHigh && distance1<=2.0){
                    pass=false;
                } else {
                    pass=true;
                }
            } else if (!nectarLaunch && !override) {
                if(hue0>=blueNectarHueLow && hue0<=blueNectarHueHigh && distance0<=2.0){
                    pass=false;
                } else if(hue1>=blueNectarHueLow && hue1<=blueNectarHueHigh && distance1<=2.0){
                    pass=false;
                } else if(hue0>=redNectarHueLow && hue0<=redNectarHueHigh && distance0<=2.0){
                    pass=false;
                } else if(hue1>=redNectarHueLow && hue1<=redNectarHueHigh && distance1<=2.0){
                    pass=false;
                } else {
                    pass=true;
                }
            }

            if (this.gamepad2.right_trigger>=0.03 && intake.getPower()<=0 && pass && !override){
                //must be opposite for them to push in same direction
                launcher0.setPower(-1);
                launcher1.setPower(1);
            } else if (!override && launcher0.getPower()<0.01) {
                launcher0.setPower(0);
                launcher1.setPower(0);
            } else if (intake.getPower()<=0 && override){
                launcher0.setPower(-1);
                launcher1.setPower(1);
            }

            if (this.gamepad2.b){
                //code for up state
                flower0.setPosition(flowerPickup0Up);
                flower1.setPosition(flowerPickUp1Up);
            } else if (this.gamepad2.a) {
                //code for down state
                flower0.setPosition(flowerPickup0Down);
                flower1.setPosition(flowerPickUp1Down);
            }

            if (this.gamepad2.leftTriggerWasReleased()) {
                intake.setPower(0);
            }

            if (this.gamepad2.dpadLeftWasPressed()){
                intake.setPower(-1);
            } else if (this.gamepad2.dpadRightWasPressed()) {
                intake.setPower(0);
            }

            if (this.gamepad2.leftStickButtonWasPressed()){
                transfer0.setPower(1);
                transfer1.setPower(1);
                transfer2.setPower(1);
            } else if (this.gamepad2.rightStickButtonWasPressed()) {
                transfer0.setPower(0);
                transfer1.setPower(0);
                transfer2.setPower(0);
            }

            if (this.gamepad2.dpad_down && powerLevel > 0 && spinnerTimer == 0) {
                powerLevel--;
                spinnerTimer = getRuntime();
            } else if (this.gamepad2.dpad_up
                    && powerLevel < spinnerPower.length - 1
                    && spinnerTimer == 0) {
                powerLevel++;
                spinnerTimer = getRuntime();
            }
            if (getRuntime() - spinnerTimer >= 0.4) {
                spinnerTimer = 0;
            }
            if (powerLevel!=3){
                if (this.gamepad2.leftBumperWasPressed()){
                    powerLevel=3;
                }
            } else if (powerLevel==3) {
                if (this.gamepad2.leftBumperWasPressed()){
                    powerLevel=0;
                }
            }

            if (!nectarLaunch) {
                if (this.gamepad2.rightBumperWasPressed()){
                    launcherBackplate.setPosition(launchNectar);
                    nectarLaunch=true;
                }
            }else if (nectarLaunch) {
                if(this.gamepad2.rightBumperWasPressed()) {
                    launcherBackplate.setPosition(launchPollen);
                    nectarLaunch = false;
                }
            }

            if (this.gamepad1.left_trigger > 0.25) {
                scale = 0.4;
            } else if (this.gamepad1.right_trigger > 0.25) {
                scale = 1;
            } else {
                scale = 0.8;
            }


            //code to run to goal position
//            if (this.gamepad1.bWasPressed()){
//                Scheduler.reset();
//                Scheduler.schedule(sequential(follow(follower,line(follower.pose(), p.of(58,58,90)).linear(follower.pose(), p.of(58,58,90)))));
//                Scheduler.execute();
//            } else if (this.gamepad1.b){
//                Scheduler.execute();
//            } else{
//                ManualDrive.driveOrHold(follower,-gamepad1.left_stick_y*scale, -gamepad1.left_stick_x*scale, -gamepad1.right_stick_x*scale);
//            }

            //reset position
            if (this.gamepad1.bWasPressed()){
                follower.setPose(p.of(10.5, 10.5, 90));
            }

            follower.update();

            spinner.setVelocity(spinnerPower[powerLevel]/60.0*28);

            telemetry.addData("Power Level", powerLevel);
            telemetry.addData("Spinner Velocity", spinner.getVelocity() / 28 * 60);
            telemetry.addData("Spinner Target Velocity", spinnerPower[powerLevel]);
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("rotation", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("hue0", hue0);
            telemetry.addData("hue1", hue1);
            telemetry.update();
        }
    }
}
