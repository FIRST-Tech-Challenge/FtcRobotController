# Team 33541 shooter simulator

Tunes the shooter + supply PIDF (`ShooterFeedController`) in a physics model. The model is
fitted to measurements from our own robot, so the tuning is done against the real robot.

| File | What it does |
|---|---|
| `ShooterPlant.java` | Physics: shooter and supply motors, flywheel, balls, battery |
| `ShooterSim.java` | Runs the robot's real controller code in the physics and searches for the best gains |
| `SysIdFit.java` | Fits the physics to logs recorded on the robot, writes `robot.properties` |
| `robot.properties` | The fitted robot numbers (created by `SysIdFit`; `ShooterSim` uses it automatically) |
| `logs/` | Put the robot logs here |

All commands run from the repo root in PowerShell. Any JDK 8+ works; Android Studio's is at
`C:\Program Files\Android\Android Studio\jbr\bin`.

## 1. Measure

1. **Weigh one ball** in grams (a kitchen scale is fine).
2. Install the robot code and run **33541: Shooter SysId** on the Driver Station.
   Battery charged, robot on blocks or safely on the floor.
   - Dpad left/right picks the test, **right bumper starts it**, **A or B stops it**.
   - **SHOOTER STEP**: run once (21 s).
   - **SUPPLY STEP**: **take the balls out first**, run once (11 s).
   - **BURST**: load 4 balls (X sets how many are loaded), set the ball blocker (Y) the way
     you shoot, pick the target with dpad up/down. Run 3 times at 3000 RPM and 3 times at
     4500 RPM (or the speeds you actually shoot at).
3. Optional but better: **film the shots in slow motion** (240 fps) next to a ruler and work
   out the average ball speed leaving the shooter for each target RPM. Without it the fit
   still matches the shooter's speed, but the ball exit speed is only an estimate.

Each test saves `/sdcard/FIRST/sysid/33541_<test>_<date>.csv` on the Control Hub.

## 2. Copy the logs to this folder

With the laptop on the robot's Wi-Fi:

```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" connect 192.168.43.1:5555
```
```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" pull /sdcard/FIRST/sysid tools/shooter-sim/logs
```

(or use Android Studio's Device Explorer and copy `/sdcard/FIRST/sysid`).
`SysIdFit` also looks in subfolders, so it doesn't matter if they land in `logs/sysid/`.

## 3. Fit the simulator to the robot

```powershell
javac -d build/sim TeamCode/src/main/java/org/firstinspires/ftc/teamcode/control/*.java tools/shooter-sim/*.java
```
```powershell
java -cp build/sim SysIdFit --ball-mass 52 --exit-speed 3000:3.9,4500:5.4 tools/shooter-sim/logs
```

Use your ball weight; leave out `--exit-speed` if you didn't film. It prints the fitted
numbers and how closely the simulation now matches each log ("Match quality", RMS error in
RPM; around 50-80 RPM is the encoder's own resolution). `tools/shooter-sim/fit/` gets a CSV
per log with measured and simulated speeds side by side; open it in Excel and chart the
columns to check the match by eye.

## 4. Tune

```powershell
java -cp build/sim ShooterSim
```

Takes about a minute. Copy the **TUNED GAINS** into `ShooterFeedController.Gains.tuned()`
(`TeamCode/.../control/ShooterFeedController.java`), install, and test. If the robot
changes (new flywheel, different balls, new wheels), record new logs and repeat.
