# TeamCode

Start with the [team developer guide](../../../../../../../../docs/index.md) or [port a standalone TeleOp](../../../../../../../../docs/teleop-migration.md).

- `opmodes/` contains driver controls, autonomous steps and bench tests.
- [Robot.java](Robot.java) coordinates the five [subsystems](subsystems/). An OpMode **uses** a `Robot`; it doesn't extend it.
- `control/` contains calculations. `util/` contains shared helpers.
- `RobotConstants.java` defines hardware names. `LauncherConfig.java` and `AimConfig.java` define shared tunables.

The active `MainTeleOpBase` still owns its hardware directly. Do not initialize `Robot` alongside it for the same devices.

[SDK sample conventions](../../../../../../../../doc/FTC_SAMPLES.md)
