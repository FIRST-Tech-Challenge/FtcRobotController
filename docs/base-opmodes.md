# Base OpModes and reuse

A base OpMode keeps the parts that must work the same way across programs. Each child supplies the decision that varies. Read [Current competition OpModes](opmodes.md) for this week's routes and controls.

## Trace a route from the Driver Station

Selecting `BlueScoring` creates one instance of that class. It **is an** `AutoBase`, which **is a** `LinearOpMode`. There is no separate `AutoBase` instance running alongside the route.

Read these excerpts from `AutoBase` together. The field and the route contract belong to the class:

```java
protected Robot robot;
protected abstract void runRoutine();
```

Inside `runOpMode()`, assignment uses the inherited field. Notice there is no second `Robot` type declaration on the left:

```java
robot = new Robot(hardwareMap, telemetry);
telemetry = robot.telemetry;
robot.init();
brakeFlower();
```

After the INIT loop, the base hands control to the selected route:

```java
if (opModeIsActive()) {
    setStep("start delay");
    waitSeconds(RobotConstants.AUTO_START_DELAY_SECONDS);
    runRoutine();
    setStep(String.format("done at %.1fs", matchTimer.seconds()));
}
```

1. The SDK calls `runOpMode()`. `BlueScoring` inherits that method from `AutoBase`.
2. The base declares `protected Robot robot;`. Inside `runOpMode()` it assigns `robot = new Robot(hardwareMap, telemetry);`, shares telemetry and calls `robot.init()`. The declaration alone creates no Robot.
3. The base handles INIT updates and the start delay. It calls `runRoutine()` on this same instance. Because the method is abstract in the base, Java runs the child's override.
4. The child can call `robot.launcher.spinUp()` through the inherited field, then call inherited helpers such as `scanForTip()` and `shoot()`. They all use the same launcher and timer.
5. When the routine returns, the base reports completion. Its `finally` block calls `robot.stop()` and removes flower power. A child does not need a second cleanup sequence.

`protected` lets the child use the field and helpers. `private` keeps details such as `tick()` and the match timer inside the base. Declaring a second `Robot robot` in the child would hide the initialized field. Use the inherited one.

## Decide where a method belongs

Consider how a parking sequence breaks down:

- **Route class:** `leaveAndPark()` chooses the order, distances and headings. A private method with the same name in two children is still two independent methods. Changing one does not change the other.
- **Base class:** `driveInches(inches, power)` combines odometry, drivetrain commands, the active check, telemetry and a stop. Every route needs those guarantees. The distance is an argument because the route chooses it.
- **Subsystem:** `Drivetrain.drive()` accepts a movement request. The drivetrain knows wheel directions and mixing, but has no reason to know which parking zone the team selected.
- **Configuration:** Shared physical setup and tunable values belong in [the appropriate settings class](configuration.md). A route-specific turn is usually clearer next to its drive step.

## Extract a shared step

Suppose two routes need the same forward move followed by a turn. First check whether those actions must always change together. If so, a helper like this could live in `AutoBase`. This is an example, not an existing method:

```java
protected void approachAndTurn(double inches, double heading, double power) {
    driveInches(inches, power);
    if (!opModeIsActive()) return;
    turnToDegrees(heading, power);
}
```

The children pass their own distances and absolute headings with positive power. The helper reuses the existing stop and pause after each movement. Before moving code, compare call order, signs, pauses, STOP handling and telemetry in **both** routes. If just one route needs an extra wait, keep that choice in the child.

## Read the existing helper contracts

- `driveInches()` measures straight-line displacement from the step's starting position. Use a positive distance and negative power to reverse. Sideways drift also contributes to displacement.
- `turnToDegrees()` compares the current heading with an absolute target. It chooses the direction once, stops when the target is crossed and does not wrap across ±180°. `driveSeconds()` uses time rather than position.
- `scanForTip()` returns a boolean. The child decides what to do on failure. `shoot()` coordinates two subsystems: the launcher opens the gate and the intake moves balls. Neither subsystem should own the whole scoring sequence.

Distance and heading loops lack individual timeouts. Press STOP if motion and pose disagree. See [the loop and telemetry](lifecycle.md) for what continues during each step.

## Compare the TeleOp pattern

`MainTeleOpBase` owns the repeated driver loop. `MainTeleOpRed` and `MainTeleOpBlue` supply `getAlliance()`. A base method can call that override without knowing which child was selected. Both drivers get the same button processing while target selection varies.

These bases share a design pattern, not a parent-child relationship with each other. `MainTeleOpBase` and `AutoBase` both extend `LinearOpMode`. A helper declared only in `AutoBase` is not available to a TeleOp. For behavior both need, consider a subsystem command or a hardware-independent calculation in `control/`.

**Source:** [AutoBase](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto/AutoBase.java) · [BlueScoring](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto/BlueScoring.java) · [MainTeleOpBase](https://github.com/Aedificatores8581/FtcRobotController24481/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/MainTeleOpBase.java)
