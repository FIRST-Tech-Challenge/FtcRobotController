# Init, update and stop

`Subsystem` requires three methods. `Robot` calls them for a group of devices. The OpMode supplies the timing: no background thread calls `robot.update()` for you. For match-specific behavior, see [Current competition OpModes](opmodes.md).

## Init: prepare once

`Intake` stores the hardware map at construction. Its `init()` uses the names to retrieve the actual controllers:

```java
intake = hardwareMap.get(DcMotor.class, RobotConstants.INTAKE_MOTOR);
transfer = hardwareMap.get(DcMotor.class, RobotConstants.TRANSFER_MOTOR);
intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
```

After [constructing Robot](architecture.md#what-new-robot-creates), call `robot.init()` before START. Each subsystem finds hardware by name and sets its initial state. For example, the drivetrain configures motor directions, odometry resets Pinpoint and the launcher closes the feeder. Keep the robot still and clear of moving parts.

`Robot.init()` tries each array entry separately. Success sets `initOk[i]` to `true`. An exception logs the subsystem name and error, leaves that entry disabled and lets the next subsystem try. A telemetry update sends the initialization results.

!!! warning "A Java reference is not a hardware check"
    If `transfer` is missing, `robot.intake` still exists. The lifecycle loop skips its `update()` and `stop()`, but `robot.intake.on()` bypasses the check and may touch a partially initialized pair. A **WARNING skipped** line does not block START. Stop and fix the configuration.

## Update: follow one pass

Suppose the [practice TeleOp](teleop-migration.md) reads forward input and a new intake button press. It calls `robot.drive.drive(...)`, then `robot.intake.toggle()`, adds its own telemetry and calls `robot.update()`.

The first command stores a request. The second writes both motor powers immediately. `Robot.update()` visits the initialized objects in this order:

1. **Drive** mixes the latest forward, strafe and turn request, scales wheel powers together if necessary, writes all four motors and reports the request.
2. **Odometry** refreshes Pinpoint. A decision earlier in this pass used the previous pose. The next decision can read the updated one.
3. **Launcher** reads actual velocity and reports target, error and elapsed spin time. This does not issue a new velocity command.
4. **Intake** reports the commanded on/off state. It cannot confirm that a ball moved.
5. **Vision** refreshes the camera result. Check freshness before treating a reading as usable.

The last drive request persists. On the next pass, centered sticks must send zeros. Skipping `drive()` does not cancel the earlier request. Two drive requests before `update()` leave only the last one. Two immediate intake commands can both reach hardware.

## Send one telemetry frame

Inside `Robot.update()`, the same index selects the success flag and its subsystem. The send happens **outside** the loop:

```java
if (!skipped.isEmpty()) telemetry.addData("WARNING skipped", skipped);
for (int i = 0; i < subsystems.length; i++) {
    if (initOk[i]) subsystems[i].update();
}
telemetry.update();
```

`MultipleTelemetry` sends the same lines to the Driver Station and FTC Dashboard. Pass the SDK telemetry to the constructor once. Add OpMode context to `robot.telemetry` before the update:

```java
robot.telemetry.addData("Requested forward", forward);
robot.update();
```

`addData()` queues a line. `Robot.update()` adds any skipped-device warning, collects subsystem lines, then calls `telemetry.update()` once. Calling it separately in each subsystem splits the frame. Calling `robot.update()` twice also repeats device reads and drive writes.

`AutoBase` assigns `telemetry = robot.telemetry`. Its private `tick()` maintains the flower hold, adds **Step**, **Match time** and **Last shot**, then calls `robot.update()`. `waitSeconds()` repeats `tick()` while waiting. A plain `sleep()` pauses that work. `stopAndPause()` deliberately sends zero drive and updates before its short sleep.

## Stop: release the outputs

`Launcher.stop()` handles both outputs. Stopping the wheel alone would leave the gate in its last position.

```java
@Override
public void stop() {
    stopFlywheel();
    retractFeeder();
}
```

In a `LinearOpMode`, use `finally` so an early return still calls `robot.stop()`. In an iterative `OpMode`, construct and initialize in `init()`, issue commands and update in `loop()`, and call `robot.stop()` in the SDK's `stop()` callback.

`Robot.stop()` calls each successfully initialized subsystem's `stop()`. Drive clears its request and zeros the wheels. Intake zeros both rollers. Launcher cuts flywheel power and closes the gate. The flywheel can coast. Odometry does not reset pose, and `Vision.stop()` currently does not stop streaming. `AutoBase` separately zeros the flower because it owns that motor.

**Trace a fault:** If **Drive** changes but the pose stays fixed, the command reached the mixer. It does not prove the wheels moved. Press STOP, then check the drivetrain and Pinpoint independently using the [subsystem reference](subsystems.md).
