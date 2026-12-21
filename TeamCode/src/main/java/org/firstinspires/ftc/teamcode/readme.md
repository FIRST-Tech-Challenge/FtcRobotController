# TeamCode

Start with the [team developer guide](../../../../../../../../docs/index.md) or [build a TeleOp with Robot and subsystems](../../../../../../../../docs/teleop-migration.md).

- `opmodes/` contains driver controls, autonomous steps and bench tests.
- [Robot.java](Robot.java) coordinates the five [subsystems](subsystems/). An OpMode **uses** a `Robot`; it doesn't extend it.
- `control/` contains calculations. `util/` contains shared helpers.
- `RobotConstants.java` defines hardware names. `LauncherConfig.java` and `AimConfig.java` define shared tunables.

Give each device one owner. If a subsystem controls a motor, use its methods instead of mapping the same motor again.

[SDK sample conventions](../../../../../../../../doc/FTC_SAMPLES.md)
