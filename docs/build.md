# Build and run the Robot Controller

A build checks the Java code and packages the app on your computer. Installing puts it on the Control Hub. Starting a selected OpMode runs it on the robot.

## Build without installing

1. [Open the project](index.md#1-open-the-project-our-programmers-use) and wait for Gradle sync.
2. Select **View → Tool Windows → Terminal**. The current directory should contain `settings.gradle` and `gradlew`.
3. On macOS or Linux, run:

    ```sh
    ./gradlew :TeamCode:assembleDebug
    ```

    On Windows PowerShell, run:

    ```powershell
    .\gradlew.bat :TeamCode:assembleDebug
    ```

Look for **`BUILD SUCCESSFUL`**. If it fails, start with the [first error](troubleshooting.md). You can stop here for a compile check. A build cannot confirm motor direction, configured device names or camera alignment.

## Install on the Control Hub

1. Confirm with a mentor that the robot is available. Installing replaces the Robot Controller app on the selected device.
2. Connect Android Studio to the team's Control Hub. Check the device name, select the **TeamCode** run configuration and choose **Run**. See [FIRST's Android Studio guide](https://ftc-docs.firstinspires.org/programming_resources/android_studio_java/Android-Studio-Tutorial.html) for connection setup.
3. Wait for the Driver Station to reconnect. Check the active hardware configuration and select the registered OpMode name. A class marked `@Disabled` builds but stays off the list.

## Verify a practice TeleOp

Use the [drive and intake example](teleop-migration.md#3-build-and-check-the-controls) for this check. Competition programs can spin the launcher or drive automatically.

1. Unload the robot, secure it with wheels clear, keep hands away from mechanisms and assign someone to STOP.
2. Tap **INIT** with the robot still. The feeder can move during initialization. If you see **WARNING skipped**, press STOP and [check the device names](subsystems.md).
3. Center the sticks. Press **START**, test one control at a time, then release it. Check both motion and telemetry.
4. Press **STOP**. Verify the motors power down and wait for any coasting parts to stop. Record the OpMode, configuration and outcome in your [pull request](workflow.md).
