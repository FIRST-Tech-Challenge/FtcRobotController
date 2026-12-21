# Cobalt Chaos · FTC 24481

Android Robot Controller for the 2026–27 BIOBUZZ season. This is the team's fork of the FIRST Tech Challenge SDK. Write robot code in [TeamCode](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/). Leave `FtcRobotController` for SDK updates.

## Team documentation

[Open the Cobalt Chaos developer guide](https://aedificatores8581.github.io/FtcRobotController24481/)

- [Start here](docs/index.md): set up Android Studio, build the app and select an OpMode.
- [Blue autonomous](docs/blue-auto.md) and [Blue TeleOp](docs/blue-teleop.md): follow the competition code step by step.
- [Build a TeleOp with Robot and subsystems](docs/teleop-migration.md): a complete practice OpMode and bench checks.
- [Understand Robot and inheritance](docs/architecture.md): decide where a change belongs.
- [Subsystem API](docs/subsystems.md): device names, method calls, units and side effects.
- [Competition OpModes](docs/opmodes.md): driver controls, autonomous routines and test modes.
- [Troubleshooting](docs/troubleshooting.md) · [Git and pull requests](docs/workflow.md)

## Build

Open this directory in Android Studio Narwhal 3 Feature Drop or later. Let Gradle sync, then run from the repository root:

```sh
./gradlew :TeamCode:assembleDebug
```

On Windows use `.\gradlew.bat :TeamCode:assembleDebug`. A build does not install the app or test hardware.

## Maintainers

[Publish the documentation](doc/PAGES.md) · [FIRST SDK notes and release history](FTC_SDK.md) · [FTC technical documentation](https://ftc-docs.firstinspires.org/)
