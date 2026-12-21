# Build the Robot Controller

Start with the Android project our programmers use. You can build it and write your first OpMode without a robot.

**Already set up?** [Build and run the app](build.md) or [write a practice TeleOp](teleop-migration.md).

**Reading the code?** Start with [Robot and subsystem objects](architecture.md). Then [trace one loop](lifecycle.md), [follow a Blue route through its base class](base-opmodes.md) and [find the setting that controls a mechanism](configuration.md).

## Prerequisites

- Install Git and Android Studio Narwhal 3 Feature Drop or later. Use the Gradle wrapper included in the project.
- For your first build, connect to the internet so Gradle can download the FTC SDK and FTC Dashboard dependencies.
- To run on hardware, use the team's Control Hub, paired Driver Station and matching robot configuration. You don't need a robot to compile.

## 1. Open the project our programmers use

If you already have the project, [update your branch](workflow.md) instead of cloning another copy.

```sh
git clone https://github.com/Aedificatores8581/FtcRobotController24481.git
cd FtcRobotController24481
git switch -c practice-teleop
```

In Android Studio, choose **File → Open**, select the folder containing `settings.gradle`, and wait for Gradle sync. Install the SDK components Android Studio requests. Do not open `TeamCode` by itself.

## 2. Find the right code

Open `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`. An **OpMode** is the program you select on the Driver Station. TeleOp reads driver inputs. Autonomous runs a sequence after START.

- **Change a driver button:** Start in `opmodes/teleop/`. [Check the active controls](teleop.md#driver-controls) before editing.
- **Change an autonomous step:** Open the selected class in `opmodes/auto/`. For shared movement or shooting behavior, open `AutoBase.java`.
- **Change how a mechanism works:** Find its owner in the [subsystem API](subsystems.md). See [Robot and inheritance](architecture.md) before adding a new class.
- **Run a diagnostic:** Inspect `opmodes/tests/` first. Some tests drive or fire automatically.

`FtcRobotController/` contains FIRST's SDK integration and samples. Copy a sample into TeamCode if needed. Don't edit the SDK to change your robot.

## 3. Check your setup

[Build without installing](build.md#build-without-installing) before editing Java. A successful first build gives you a baseline for your changes.
