# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

This repo is for FTC **team 33541**. Name OpModes with a `33541:` prefix and group `"33541"`. The Control Hub must be named `33541-RC` and the Driver Station `33541-DS`.

The official FIRST Tech Challenge (FTC) SDK, v12.0, for the BIOBUZZ (2026-2027) season. It builds the Android Robot Controller app that runs on a Control Hub or a robot phone. Team robot code goes in the `TeamCode` module. The SDK itself (RobotCore, Hardware, Vision, Blocks, OnBot Java, etc.) comes as prebuilt Maven artifacts (`org.firstinspires.ftc:*:12.0.0` in `build.dependencies.gradle`), not as source.

## Commands

Use `gradlew.bat` on Windows and `./gradlew` elsewhere.

- Build debug APK: `gradlew.bat :TeamCode:assembleDebug`
- Install on a connected Control Hub or phone over adb: `gradlew.bat :TeamCode:installDebug`
- Clean: `gradlew.bat clean`
- Lint: `gradlew.bat :TeamCode:lintDebug`

The project has no unit or instrumented tests (no `src/test` or `src/androidTest`). OpModes are verified by running them on the robot from the Driver Station app.

## Architecture

- **`TeamCode`** (`com.android.application`, package `org.firstinspires.ftc.teamcode`) is the app module that gets installed, and it's where all team code goes. It depends on `:FtcRobotController`.
- **`FtcRobotController`** (`com.android.library`) holds the activity, `FtcRobotControllerActivity`, plus `FtcOpModeRegister` and the sample OpModes in `org.firstinspires.ftc.robotcontroller.external.samples`. Treat this module as SDK code: don't edit it, because changes make SDK upgrades harder to merge.
- **Build config is shared.** `build.common.gradle` (signing, SDK levels, ABI filters, NDK) and `build.dependencies.gradle` are applied by the module build files, and their headers say to avoid editing them. Put customizations in `TeamCode/build.gradle`. `versionCode` and `versionName` are parsed from `FtcRobotController/src/main/AndroidManifest.xml` at build time.
- **Constraints:** Java 8 source/target compatibility (no newer language features in team code), `compileSdk` 30, `minSdk` 24, `targetSdk` 28. These are fixed by the SDK and can't be raised. AGP is 8.13.2, and the Gradle daemon toolchain is JetBrains JDK 25 (`gradle/gradle-daemon-jvm.properties`).

## OpModes

- An OpMode is a class extending `LinearOpMode` (`runOpMode()`) or `OpMode` (`init`/`loop` iterative style). It's registered by annotating it with `@TeleOp(name=..., group=...)` or `@Autonomous(...)`. The SDK finds annotated classes automatically, so you don't need to register them by hand in `FtcOpModeRegister`, which is the retired mechanism.
- `@Disabled` hides an OpMode from the Driver Station list. All samples carry it, so remove it after copying a sample into TeamCode.
- Hardware is looked up by the name given in the robot configuration on the Driver Station, e.g. `hardwareMap.get(DcMotor.class, "left_drive")`. These names must match the active configuration.
- Sample naming conventions (see `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/readme.md`):
  - `Basic*`: OpMode skeletons
  - `Sensor*`: a single sensor (Sensor-Company-Type)
  - `Robot*`: a simple drivetrain (Robot-Mode-Action-OpModeType)
  - `Concept*`: one concept (Concept-Topic-OpModeType)
- Breaking change in v12.0: `AprilTagDetection` can now be a singleton or a cluster. Check `instanceof AprilTagSingleDetection` (or the cluster type) and cast before you access fields. The README's Release Information section has the details.
- `TeamCode/src/main/res/xml/teamwebcamcalibrations.xml` holds custom webcam calibrations for vision.

## References

- FTC docs: https://ftc-docs.firstinspires.org/
- SDK Javadoc: https://javadoc.io/doc/org.firstinspires.ftc
