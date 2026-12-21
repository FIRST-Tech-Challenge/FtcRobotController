# Build the Robot Controller

Use this guide to build Cobalt Chaos's BIOBUZZ app from `master`. An **OpMode** is the Java program you select on the Driver Station. TeleOp programs read driver input. Autonomous programs run a sequence after START.

**Writing a TeleOp?** Start with [Build a TeleOp with Robot and subsystems](teleop-migration.md). You'll use the sticks to drive and a bumper to toggle the intake.

## Prerequisites

- Install Git and Android Studio Narwhal 3 Feature Drop or later. Use the Gradle wrapper included in the project.
- For your first build, connect to the internet so Gradle can download the FTC SDK and FTC Dashboard dependencies.
- To run on hardware, use the team's Control Hub, paired Driver Station and matching robot configuration. You don't need a robot to compile.

## 1. Open the team project

If you already have the project, [update your branch](workflow.md) instead of cloning another copy.

```sh
git clone https://github.com/Aedificatores8581/FtcRobotController24481.git
cd FtcRobotController24481
git switch -c practice-teleop
```

In Android Studio, choose **File → Open**, select the folder containing `settings.gradle`, and wait for Gradle sync. Install the SDK components Android Studio requests. Do not open `TeamCode` by itself.

## 2. Build without installing

Open **View → Tool Windows → Terminal**. On macOS or Linux, run:

```sh
./gradlew :TeamCode:assembleDebug
```

On Windows, run `.\gradlew.bat :TeamCode:assembleDebug`. Expect `BUILD SUCCESSFUL`. If the build fails, start with the [first reported error](troubleshooting.md).

## 3. Find the right code

Open `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`. Paths in this guide start there unless stated otherwise.

- **Change a driver button:** Start in `opmodes/teleop/`. [Check the active controls](opmodes.md) before editing.
- **Change an autonomous step:** Open the selected class in `opmodes/auto/`. For shared movement or shooting behavior, open `AutoBase.java`.
- **Change how a mechanism works:** Find its owner in the [subsystem API](subsystems.md). See [Robot and inheritance](architecture.md) before adding a new class.
- **Run a diagnostic:** Inspect `opmodes/tests/` first. Some tests drive or fire automatically.

`FtcRobotController/` contains FIRST's SDK integration and samples. Copy a sample into TeamCode if needed. Don't edit the SDK to change your robot.

## 4. Verify on the robot

1. Ask a mentor to confirm that the robot is available. Installing replaces the Robot Controller app on the selected device.
2. Remove game pieces, secure the robot with wheels clear and keep hands away from moving parts. Assign someone to STOP.
3. Select the **TeamCode** run configuration and the correct Control Hub in Android Studio. Choose **Run**.
4. On the Driver Station, select the exact practice OpMode name. Tap **INIT** with the robot still. Check telemetry for skipped hardware. If anything required is missing, press **STOP** before START.
5. Test one control at a time. Release it, verify the expected response and press **STOP**. Record the OpMode, configuration and results in your [pull request](workflow.md).

For device setup, see [FIRST's Android Studio guide](https://ftc-docs.firstinspires.org/programming_resources/android_studio_java/Android-Studio-Tutorial.html).
