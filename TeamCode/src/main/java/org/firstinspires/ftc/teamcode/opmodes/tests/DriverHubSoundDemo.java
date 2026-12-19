package org.firstinspires.ftc.teamcode;

import com.qualcomm.ftccommon.SoundPlayer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Driver Hub Sound Demo")
public class DriverHubSoundDemo extends LinearOpMode {

    private boolean soundPlaying = false;

    @Override
    public void runOpMode() {
        // Look up the resource ID of res/raw/score_alert.wav
        int soundID = hardwareMap.appContext.getResources().getIdentifier(
                "abandonship", "raw", hardwareMap.appContext.getPackageName());

        // Preload the sound so there is no delay on the first play
        if (soundID != 0) {
            SoundPlayer.getInstance().preload(hardwareMap.appContext, soundID);
        }

        waitForStart();

        while (opModeIsActive()) {
            // Trigger sound when A is pressed (and nothing is currently playing)
            if (gamepad1.a && !soundPlaying && soundID != 0) {
                playSoundOnDriverHub(soundID);
            }

            telemetry.addData("Sound Playing", soundPlaying);
            telemetry.update();
        }
    }

    private void playSoundOnDriverHub(int soundID) {
        SoundPlayer.PlaySoundParams params = new SoundPlayer.PlaySoundParams();
        params.loopControl = 0; // 0 = play once, -1 = loop indefinitely
        params.waitForNonLoopingSoundsToFinish = true;

        soundPlaying = true;
        SoundPlayer.getInstance().startPlaying(
                hardwareMap.appContext,
                soundID,
                params,
                null,
                () -> soundPlaying = false // Reset flag when playback finishes
        );
    }
}