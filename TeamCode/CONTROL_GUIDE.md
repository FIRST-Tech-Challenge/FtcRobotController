# 命令状态、超时与调试

移动命令、等待命令和命令组通过 `getResult()` 报告状态：

- `RUNNING`：尚未完成（也包括未初始化）。
- `SUCCEEDED`：到位并稳定、走完指定距离，或计时结束。
- `TIMED_OUT`：位置/距离命令超过 `timeoutMs`。
- `INTERRUPTED`：被取消。

位置/距离命令的 `timeoutMs = 0` 仍表示不设置超时。普通 `WaitCommand` 结束属于成功；放进 `ParallelRaceGroup` 并不会自动变成超时失败。需要判断移动超时时，直接使用移动命令的 `timeoutMs`。

## 超时后是否继续

`SequentialCommandGroup` 默认采用 `STOP`：任一步超时，结束序列，不初始化下一步。`MyAuto` 和 `AutoExample` 已采用此行为。

确实需要继续时显式设置：

```java
Command routine = new SequentialCommandGroup(
        SequentialCommandGroup.TimeoutPolicy.CONTINUE,
        move.moveToPosition(odo, 24, 0, 0, 3000),
        new WaitCommand(0.5)
);
```

`CONTINUE` 会执行后续步骤，但最终结果仍为 `TIMED_OUT`，不会把发生过的超时报告为成功。并行组会将移动命令的超时传给外层序列；`ParallelCommandGroup` 仍等待所有分支结束，`ParallelRaceGroup` 则在任一分支完成后中断其他分支。

自定义命令如果有超时或取消状态，需要覆盖 `getResult()`；接口默认实现仅区分运行中与成功。

## 遥测

两个自动 OpMode 显示序列步骤、当前子命令、结果、目标位置/角度与误差。Field-Centric TeleOp 显示正在调度的命令。驾驶 OpMode 和电机方向测试还显示：

- `loop period (ms)`：本次与上次循环开始之间的间隔，包含上次遥测传输及等待；第一次为 0。
- `loop work before telemetry (ms)`：本次开始到提交遥测之前的工作耗时。

复用接口：`command.getDiagnostics()` 或 `LoopDiagnostics.addCommand(telemetry, "auto ", command)`。

## 计时与退出

四个计时命令保留原构造函数，默认使用 `System.nanoTime()`。额外构造函数的最后一个参数为 `LongSupplier`，返回单调纳秒，可在测试中手动推进，无须 sleep。对外持续时间仍使用原来的秒/毫秒单位。机构模板的 PID 也使用单调时钟，并在重新启用时重置计时。

驾驶及自动 OpMode 在 `finally` 中停机；使用调度器的 OpMode 先取消命令，即使取消回调抛出异常也会执行底盘停止。新增机构时，命令的 `end()` 应负责停止该机构。

## 验证

```sh
./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug --offline
```

使用 JDK 17。逻辑测试覆盖超时边界、显式继续策略、嵌套组超时、到位稳定等待、命令复用、计时器回绕和取消清理。电机方向、PID 参数及实机到位效果仍需在机器人上验证。
