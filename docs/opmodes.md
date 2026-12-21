# Current competition OpModes

**Living guide, not a final specification.** Our programmers update these pages every week with the drivers. This snapshot describes source code reviewed on December 21, 2026. It does not certify the build installed on the robot.

## Select a program

- [Auto Base and Op Modes](auto.md) covers the shot decision and all six programs grouped by parking route.
- [Main Teleop Base and Op Modes](teleop.md) covers both alliances, gamepads and aiming.

Select the **registered name** on the Driver Station. Look in **Competition** for autonomous and **Main** for TeleOp. `@Disabled` hides an entry even if the file compiles. A folder called `tests` does not prevent a program from running.

## Weekly student update

1. Open `docs/auto.md` for routes or `docs/teleop.md` for controls and aiming. Compare the registered names and code with the build used at practice.
2. Walk through the controls with a driver. Check button thresholds, overrides, what happens on release and target loss. For each changed auto, check the start side, tag range, timeout, shot decision and parking steps. Update any affected diagram in `docs/assets/`.
3. Update the affected page's review date and record **build or commit, observed result, and what remains untested**. If practice was canceled, mark the change **code only**. Do not present a planned route as running code.
4. Include the docs in the [same pull request](workflow.md) as the code. Ask one of our programmers to compare the guide with telemetry. After merge, check the automatic Pages deployment.

Change [Robot ownership](architecture.md), [lifecycle](lifecycle.md), [base OpModes](base-opmodes.md) or [configuration](configuration.md) only when the shared design changes. A new button or parking distance belongs here.

## Bench tests

Read the selected test's `runOpMode()` before INIT. `Launcher Parity Test` can feed balls. `Flywheel Stability Test` runs the wheel until stopped. `Odom Auto - 2 Flowers` drives the robot. Tests may map hardware directly or use their own settings. A passing test does not establish that the competition OpMode uses the same code.
