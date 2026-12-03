# 机器人程序指南 (ROBOT_GUIDE)

这是这套 FTC 程序的**使用 + 调参 + 扩展**说明书。

- **新手**：从头往下读，照着 [3 快速上手](#3-快速上手让机器人动起来) → [4 第一次上机](#4-第一次上机标定五步) 一步步做。
- **老手 / 查东西**：用下面目录跳转。不懂的词看最后的 [词汇表](#13-词汇表)。

> 一条总原则：**所有能调的数字都在一个文件里 —— [`utils/Constants.java`](utils/Constants.java)**。里面用 `[必调]`（不改跑不正常）、`[校准]`（按硬件型号填）、`[调优]`（看手感/效果）标了优先级。

### 目录
1. [整体怎么运作（心智模型）](#1-整体怎么运作心智模型)
2. [项目结构速览](#2-项目结构速览)
3. [快速上手：让机器人动起来](#3-快速上手让机器人动起来)
4. [第一次上机：标定五步](#4-第一次上机标定五步)
5. [调参参考：Constants 全清单](#5-调参参考constants-全清单)
6. [OpMode 一览](#6-opmode-一览)
7. [命令框架（子系统 / 命令 / 调度器）](#7-命令框架子系统--命令--调度器)
8. [手柄：边沿检测 & 按键绑定](#8-手柄边沿检测--按键绑定)
9. [FTC Dashboard：看位姿 & 实时调参](#9-ftc-dashboard看位姿--实时调参)
10. [Pedro Pathing：路径跟随](#10-pedro-pathing路径跟随)
11. [跑测试](#11-跑测试)
12. [常见问题 / 排错](#12-常见问题--排错)
13. [词汇表](#13-词汇表)

---

## 1. 整体怎么运作（心智模型）

一句话：**OpMode 是入口，它每个循环让"调度器"跑"命令"，命令操作"子系统"，子系统给电机发功率；所有数字参数都来自 Constants。**

```
  你按手柄 / 自动开始
         │
         ▼
   OpMode  ← 一个可运行程序 (@TeleOp 手动 / @Autonomous 自动)
         │  循环里反复调用
         ▼
   CommandScheduler  ← 调度器：同时管多条命令
         │   每条命令"占用"它需要的子系统(谁也别抢谁)
         ▼
   Command  ← 一个动作：走到某点 / 抬臂 / 等待…
         │   发指令给
         ▼
   Subsystem  ← 子系统：底盘 / 机械臂 / intake …
         │   输出功率
         ▼
   电机 / 舵机 / 传感器
         ▲
         │  所有可调数字
   Constants.java
```

两种用法都基于这套：
- **手动 (TeleOp)**：底盘的"默认命令"读手柄驱动；你按键再触发别的命令。
- **自动 (Autonomous)**：把一串命令拼成"命令组"丢给调度器跑。

> 不想用调度器也行：最简单的手动 OpMode（`MecanumTeleOp`）直接调 `drive.drive(前, 横, 转)`，不碰命令框架。

---

## 2. 项目结构速览

代码按"从上到下、从抽象到底层"分了几个文件夹。打个比方：开车时你只管踩油门、打方向（`opmode/`），不用管发动机里怎么烧油（`hardware/`）。

**新手先认识两个就够**，其它等用到再回来翻：
- **`opmode/`** —— 你在驱动站里点的那些程序（开车、自动、标定都在这）。
- **`utils/Constants.java`** —— 所有要调的数字（电机名字、方向、PID…）集中在这一个文件。

大致分层（上面那层"使唤"下面那层）：

```
opmode/                      你点的程序（入口）
   │ 用
command/ + subsystem/        做什么动作 + 对哪个机构做
   │ 用
control/ hardware/ sensor/   怎么算功率、驱动电机、读传感器
   │ 读
utils/Constants              所有可调数字
```

完整清单（用到再查）：

```
opmode/      ← 机器人入口（你部署后在驱动站看到的就是这些）
  MecanumTeleOp        手动驾驶（机器人坐标系，最简，不用调度器）
  FieldCentricTeleOp   手动驾驶（场地坐标系，用 IMU + 调度器 + 默认命令）
  AutoExample          自动示例（命令组 + 里程计 + IMU）
  MotorDirectionTest   标定：驱动电机方向/名称
  OdometryTest         标定：死轮方向/几何（+ Dashboard 画位姿）
  ImuTest              标定：IMU 朝向

control/     ← 控制层
  TeleOpController     forward/strafe/turn → 四轮功率（死区/曲线/加速度限制）
  PID                  通用 PID 闭环控制器

subsystem/   ← 子系统（机构的统一接入点）
  Subsystem            子系统接口（periodic()）
  DriveSubsystem       底盘子系统（包住 TeleOpController）
  ExampleSubsystem     ★ 机构模板：赛季揭晓后照它加新机构 ★

command/     ← 命令框架
  Command, CommandScheduler   命令接口 + 多子系统并发调度器（含按键绑定）
  DefaultDriveCommand          底盘默认命令（手柄驱动）
  Move                         移动命令工厂
  MoveDistanceCommand          走指定距离（编码器反馈）
  MoveToPositionCommand        走到坐标（里程计反馈，带到位稳定判据）
  MoveSpeedTimeCommand         按速度走固定时间
  Sequential/Parallel/ParallelRaceCommandGroup   顺序 / 并行 / 竞速(超时)
  WaitCommand, InstantCommand  等待 / 一次性动作

input/       ← 输入
  InputProcessor      死区 + 曲线
  GamepadEx           边沿检测手柄（wasJustPressed…）
  Toggle              开关锁存（按一下翻一次）

sensor/      ← 传感器
  Encoder             编码器（死轮里程计 / 驱动距离）
  Odometry            双定位轮里程计（使用 Hub IMU 航向）
  RobotIMU            Hub 内置 IMU 封装
  Potentiometer       模拟电位器（有限行程机构用，如臂/伸缩）

hardware/    ← 硬件层
  DriveHardware       四个驱动电机
  DriveMath           麦轮解算 + 场地→机器人坐标旋转

utils/       ← 工具
  Constants           ★ 所有可调参数都在这 ★
  DashboardField      把位姿画到 FTC Dashboard 场地图
  MathUtils           数学工具
  SlewRateLimiter     加速度限制器

pedroPathing/  ← Pedro 路径跟随（外部库，见第 10 节）
src/test/java/ ← JUnit：坐标、控制、调度器、里程计、Pedro 坐标转换
```

---

## 3. 快速上手：让机器人动起来

只想先把车开起来？三步：

1. **接线 + 配置名字**：在驱动站 **Configure Robot** 里把四个驱动电机命名为 `FL` `FR` `RL` `RR`（和 [`Constants`](utils/Constants.java) 里默认名一致）。
2. **部署**：Android Studio 点 Run，装到 Robot Controller。
3. **开车**：驱动站 OpMode 列表选 **`Mecanum TeleOp`** → INIT → ▶：
   - **左摇杆** = 平移（前后 + 左右横移）
   - **右摇杆 X** = 转向

如果有的轮子转反了（推前进却往后/原地打转），别急——下一节标定专门修这个。

> 普通手动驾驶用四个驱动电机。场地相对驾驶还用 Hub IMU，位姿自动再加两个定位轮。

---

## 4. 第一次上机：标定五步

"标定" = 把程序里的参数和你这台**真机器人**对上号。新车第一次跑，按下面顺序走一遍——**每步修好了再下一步**。每步都有一个专门的小程序（驱动站里 group 叫 **Calibration**）。

```
①电机方向  →  ②IMU  →  ③定位轮  →  ④场地驾驶  →  ⑤自动
  能开车        朝向准     位置准       验证融合       调 PID
```

一眼看全（细节在下面每一步）：

| 步 | 跑哪个 OpMode | 看什么 | 不对就改 |
|---|---|---|---|
| ① | `Calib: Motor Direction` | 按 A/B/X/Y，每个轮子都该向前转 | `FL/FR/RL/RR_REVERSED` |
| ② | `Calib: IMU` | 逆时针转 heading 增大 | `IMU_LOGO/USB_DIRECTION` |
| ③ | `Calib: Odometry` | 前进 forward 增大、右移 strafe 增大、原地转时 X/Y 稳定 | `ODO_*_REVERSED` / `ODO_WHEEL_DIAMETER` / `ODO_*_OFFSET` |
| ④ | `Field-Centric TeleOp` | 往前推车朝同一方向走（不看车头） | 不对就回查 ②③ |
| ⑤ | `Auto Example` | 走方形回原点准不准 | `TRANSLATION_*` / `HEADING_*` + 容差 |

### 第 1 步：驱动电机方向 → 跑 `Calib: Motor Direction`
- 按住 **A / B / X / Y** 分别只转 **FL / FR / RL / RR** 一个轮子。
- 每个轮子都应该"向前"转。**哪个反了，去 `Constants` 翻它的 `FL/FR/RL/RR_REVERSED`**（`true`↔`false`）。
- 如果按 A 转的不是左前轮，说明设备名接错了，改配置或 `*_NAME`。
- ✅ 过了这步，`Mecanum TeleOp` 就能正常开了。

### 第 2 步：IMU 朝向 → 跑 `Calib: IMU`
- 转动机器人，**逆时针 (CCW) 转时 heading 应增大**。
- 设置 `IMU_LOGO_DIRECTION` 和 `IMU_USB_DIRECTION`，让它们匹配 Hub 实际安装方向（取值 `UP/DOWN/LEFT/RIGHT/FORWARD/BACKWARD`）。
- 按 **A** 把当前朝向归零。

### 第 3 步：定位轮方向和偏移 → 跑 `Calib: Odometry`
- 遥测显示两个定位轮的读数和位姿，Dashboard 同时画出机器人。
- 手推机器人验证方向。向前推时 `forward` 增大，向右推时 `strafe` 增大。方向相反就翻对应的 `ODO_*_REVERSED`。
- 按 **A** 将当前位置和朝向设为 (0,0,0)，再分别前推和右推已知距离，核对 X/Y 的英寸读数。
- 测量两个定位轮中心到车体旋转中心的偏移，填入 `ODO_FORWARD_Y_OFFSET` 和 `ODO_STRAFE_X_OFFSET`。原地逆时针转 90°，检查 heading 接近 +90°，而 X/Y 基本不动。

### 第 4 步：场地相对驾驶 → 跑 `Field-Centric TeleOp`
- 左摇杆方向相对**场地**（不管车头朝哪，往前推就朝同一方向走）。
- **OPTIONS 键**：把当前朝向设为"场地前方"。验证 IMU + 命令框架都通了。

### 第 5 步：自动 → 跑 `Auto Example`
- 演示走个方形再回原点。分别调 `TRANSLATION_KP/KI/KD`、`HEADING_KP/KI/KD` 和到位容差（见第 5 节）。
- 想要平滑曲线路径 → 上 Pedro（第 10 节）。

---

## 5. 调参参考：Constants 全清单

全项目坐标约定：`+X` 向机器人前方、`+Y/strafe` 向右、heading/turn 逆时针为正。手柄右摇杆向右是顺时针输入，TeleOp 会在边界处自动取反。

### 5.1 设备名（驱动站 Configure Robot 里必须一字不差）

| 设备 | 类型 | 默认名 (Constants) |
|------|------|--------------------|
| 左前驱动电机 | DcMotor | `FL` |
| 右前驱动电机 | DcMotor | `FR` |
| 左后驱动电机 | DcMotor | `RL` |
| 右后驱动电机 | DcMotor | `RR` |
| 前后定位轮 | DcMotor（编码器口） | `odoLeft` |
| 横移定位轮 | DcMotor（编码器口） | `odoBack` |
| 内置 IMU | IMU | `imu` |

> 两只 goBILDA 定位轮分别接 REV Hub 的电机编码器口。轮子互相垂直，一个测前后，一个测横移。配置名是所插电机端口在驱动站里的名字。

### 5.2 参数清单（按优先级）

| 标记 | 参数 | 怎么定 |
|------|------|--------|
| **[必调]** | `FL/FR/RL/RR_NAME` | 和配置里的名字一致 |
| **[必调]** | `FL/FR/RL/RR_REVERSED` | 第 1 步标定：四轮都要"正功率前进" |
| **[必调]** | `ODO_FORWARD_Y_OFFSET` | 前后定位轮的横向偏移（英寸），车体中心右侧为正 |
| **[必调]** | `ODO_STRAFE_X_OFFSET` | 横移定位轮的前后偏移（英寸），车体中心前方为正 |
| **[必调]** | `ODO_FORWARD_NAME` / `ODO_STRAFE_NAME` | 对应两个定位轮所插的编码器端口名 |
| **[必调]** | `ODO_*_REVERSED` | 第 3 步校准方向 |
| **[必调]** | `ODO_TICKS_PER_REVOLUTION` / `ODO_WHEEL_DIAMETER` | 两种 goBILDA 定位轮都是每转 2000 tick。默认 4-Bar 是 `32.0 / 25.4` 英寸，Swingarm 改成 `48.0 / 25.4` |
| **[必调]** | `IMU_LOGO_DIRECTION` / `IMU_USB_DIRECTION` | 第 2 步按 Hub 安装方向设置 |
| **[必调]** | `IMU_NAME` | 和配置里一致 |
| [校准] | `TICKS_PER_REVOLUTION` / `WHEEL_DIAMETER` | 驱动电机规格，`MoveDistance` 用 |
| [调优] | `DRIVE_KP/KI/KD` | `MoveDistance` 距离 PID |
| [调优] | `TRANSLATION_KP/KI/KD` | `MoveToPosition` X/Y（inch）PID |
| [调优] | `HEADING_KP/KI/KD` | `MoveToPosition` 航向（degree）PID |
| [调优] | `POSITION_TOLERANCE` / `HEADING_TOLERANCE` / `POSITION_SETTLING_MS` | 自动到位的容差 + 稳定时间 |
| [调优] | `DISTANCE_TOLERANCE` | `MoveDistance` 到位容差 |
| [调优] | `DEADZONE` / `CURVE_POWER` | 摇杆死区 / 输入曲线（手感） |
| [调优] | `MAX_ACCELERATION` / `DRIVE_SLEW_ENABLED` | 加速度限制（防打滑/护齿轮） |

### 5.3 PID 调法
1. 先 `KI = KD = 0`，慢慢加 `KP`，直到机器人在目标附近**刚开始来回震荡**。
2. 加 `KD` 把震荡压下去（变稳）。
3. 如果**总差一点点到不了**目标，再加一点点 `KI`。
4. 典型范围：`KP 0.1~1.0`、`KI 0~0.1`、`KD 0.01~0.5`。

> **加速度限制 (slew)**：默认只作用于 TeleOp，单位是“每秒功率变化量”；自动命令走 raw drive，天然绕过摇杆死区、曲线和 slew。

---

## 6. OpMode 一览

| 名称 (驱动站显示) | 类型 | 干什么 | 关键操作 |
|---|---|---|---|
| `Mecanum TeleOp` | TeleOp | 机器人坐标系手动驾驶（最简） | 左摇杆平移，右摇杆 X 转向 |
| `Field-Centric TeleOp` | TeleOp | 场地坐标系手动（IMU + 框架范例） | 同上；OPTIONS 重置朝向 |
| `Auto Example` | Auto | 命令组走方形（自动模板） | 看 telemetry / Dashboard |
| `Calib: Motor Direction` | TeleOp | 标驱动电机方向 | A/B/X/Y 分别转 FL/FR/RL/RR |
| `Calib: Odometry` | TeleOp | 标死轮方向 + 几何 | 手推；A 重置 |
| `Calib: IMU` | TeleOp | 标 IMU 朝向 | 转机器人；A 归零 |
| `Tuning` | TeleOp | Pedro 官方标定套件（见第 10 节） | 照 Pedro 文档 |

---

## 7. 命令框架（子系统 / 命令 / 调度器）

> 这节是全篇最抽象的一块。先用一个比喻讲通，再看代码就不难了。

### 7.1 用"餐厅后厨"理解
把机器人想成一个餐厅后厨：

- **子系统 (Subsystem)** = 后厨的**工位**（炒锅、配菜台、打包台）。底盘、机械臂、intake 各算一个工位。**一个工位同一时间只能干一件事。**
- **命令 (Command)** = **一道菜的做法**。它会用到某些工位（"宫保鸡丁"要用炒锅）。
- **调度器 (CommandScheduler)** = **主管**。同时安排很多道菜，但保证一个工位不被两道菜抢；新订单要用正忙的炒锅，就把炒锅上那道旧菜**撤下来**。
- **默认命令** = 工位**没活时的默认动作**（炒锅闲着就擦一擦）。底盘没别的命令时，默认就是读手柄开车。

两条关键规则：
- **用不同工位的菜能一起做** → 开车的同时抬臂。
- **抢同一工位的会互相打断** → 两条命令都要底盘，后来的接管。

```
主管(调度器) 同时管:
   命令A 走到得分点 ──用──▶ 底盘工位   ┐
   命令B 抬臂到高位 ──用──▶ 机械臂工位 │  A、B 工位不同 → 一起做
   命令C 又要走位   ──用──▶ 底盘工位   ┘  C 和 A 抢底盘 → A 被撤, C 接管
```

对应到代码：子系统 `implements Subsystem`（有个每循环调用的 `periodic()`）；命令 `implements Command`，用 `getRequirements()` 声明它要哪个工位；调度器 `CommandScheduler` 负责分配和打断。

### 7.2 写自动（顺序 / 并行 / 超时）

```java
DriveSubsystem drive = new DriveSubsystem(hardwareMap);
drive.setSlewEnabled(false);            // 可省略：自动命令已走 raw drive
Odometry odo = new Odometry(hardwareMap);
Move move = new Move(drive);
CommandScheduler scheduler = new CommandScheduler();

Command routine = new SequentialCommandGroup(
    move.moveToPosition(odo, 24, 0, 0, 3000),   // 走到(24,0) 朝向0° 超时3秒
    new WaitCommand(0.3),                         // 停0.3秒
    move.moveToPosition(odo, 24, 24, 90, 3000),  // 走到(24,24) 转到90°
    new InstantCommand(() -> claw.open())         // 一次性动作(开爪子)
);

waitForStart();
odo.resetPosition();
scheduler.schedule(routine);
while (opModeIsActive() && scheduler.isScheduled(routine)) {
    scheduler.run();                    // 每循环必须调一次
}
drive.stop();
```

**命令组怎么选：**

| 命令组 | 行为 | 典型用途 |
|---|---|---|
| `SequentialCommandGroup` | 一条接一条 | 最常用：分步动作 |
| `ParallelCommandGroup` | 同时做，**全部**完成才往下 | 一边走一边抬臂 |
| `ParallelRaceGroup` | 同时做，**任一**完成就停其余 | 加超时保护 |

```java
// "走到位，但最多给 2 秒" —— 超时保护
new ParallelRaceGroup(
    move.moveToPosition(odo, 48, 0, 0, 0),
    new WaitCommand(2.0)
);
```

> **到位稳定判据**：`MoveToPosition` 不会一进容差就算完，而要在 `POSITION_TOLERANCE` / `HEADING_TOLERANCE` 内**连续保持 `POSITION_SETTLING_MS` 毫秒**才算到位 —— 防止在终点反复抖。嫌慢/嫌抖就调这三个值。

### 7.3 手动 + 默认命令（见 `FieldCentricTeleOp`）

```java
DriveSubsystem drive = new DriveSubsystem(hardwareMap);
RobotIMU imu = new RobotIMU(hardwareMap);
GamepadEx driver = new GamepadEx(gamepad1);
CommandScheduler scheduler = new CommandScheduler();

// 底盘空闲时自动跑手柄驱动
scheduler.setDefaultCommand(drive, new DefaultDriveCommand(drive, gamepad1, imu));
// 按一下 OPTIONS 重置朝向(边沿绑定，按一次=一次)
scheduler.whenPressed(driver, GamepadEx.Button.OPTIONS, new InstantCommand(imu::reset));

waitForStart();
while (opModeIsActive()) {
    scheduler.run();                    // 同时帮你 poll 手柄绑定
}
```

### 7.4 ★ 赛季揭晓后怎么加一个机构 ★
2026-27 game 一公布，按这个套路把新机构插进来（**框架本身不用动**）：
1. 复制 [`subsystem/ExampleSubsystem.java`](subsystem/ExampleSubsystem.java) → 比如 `ArmSubsystem`；构造里 `hardwareMap.get(...)` 你的电机/舵机 + 传感器，在 `periodic()` 里 `motor.setPower(...)`。
2. 把机构参数（KP、各预设位）加到 `Constants`。
3. 写命令（`implements Command`），`getRequirements()` 返回 `Collections.singleton(arm)`，`execute()` 里调机构方法。
4. OpMode 里 `scheduler.register(arm)`（或给它 `setDefaultCommand`），按键 `scheduler.whenPressed(...)` 触发。它就和底盘并发跑了。

---

## 8. 手柄：边沿检测 & 按键绑定

**问题**：循环一秒跑 ~50 次，`gamepad1.a` 在你按住时**每一圈都是 true**。所以 `if (gamepad1.a) reset();` 按一下会执行几十次。

**解决**：用 [`GamepadEx`](input/GamepadEx.java) 检测"刚按下/刚松开"的那一瞬间（边沿）。

```java
GamepadEx g = new GamepadEx(gamepad1);
// 每循环:
g.readButtons();                                 // 先快照一次
if (g.wasJustPressed(GamepadEx.Button.A)) { ... } // 刚按下(按一次=一次)
if (g.isDown(GamepadEx.Button.RIGHT_BUMPER)) { ... } // 当前是否按着
if (g.wasJustReleased(GamepadEx.Button.B)) { ... }   // 刚松开
```

**开关锁存** [`Toggle`](input/Toggle.java)（按一下切一次模式，如慢速档）：
```java
Toggle slow = new Toggle();
boolean isSlow = slow.update(g.wasJustPressed(GamepadEx.Button.LEFT_BUMPER));
double scale = isSlow ? 0.4 : 1.0;
```

**接进调度器（推荐）**：让调度器自动 poll 手柄，按键直接触发命令——这时**不要**自己再调 `readButtons()`：
```java
scheduler.whenPressed(g, GamepadEx.Button.A, someCommand);   // 按下触发一次
scheduler.whileHeld(g, GamepadEx.Button.B, someCommand);     // 按住期间运行，松开取消
```

> 按键枚举：`A B X Y / DPAD_UP DOWN LEFT RIGHT / LEFT_BUMPER RIGHT_BUMPER / OPTIONS START BACK`。摇杆/扳机用 `g.leftStickX()` 等，或 `g.raw()` 拿原始 `Gamepad`。

---

## 9. FTC Dashboard：看位姿 & 实时调参

FTC Dashboard 是电脑浏览器里的调试面板。机器人开热点后，开 **`http://192.168.43.1:8080/dash`**。

**实时改参数**：`Constants` 标了 `@Config`，左边 Configuration 面板里就是它的字段。控制循环每次读取的参数（例如容差、最大功率、slew rate）会即时生效；构造对象时快照的 PID、编码器换算、设备名和 IMU 安装方向需要重新 INIT 对应 OpMode。

**实时看位姿**：用 [`DashboardField`](utils/DashboardField.java) 把机器人画在场地图上（圆 = 机器人，线 = 朝向）。调里程计、看自动路径全靠它：
```java
DashboardField field = new DashboardField();
// 每循环:
odometry.updatePosition();
field.draw(odometry);                       // 画当前位姿
// 或带目标点: field.draw(x, y, heading, targetX, targetY);
```
`OdometryTest` 和 `AutoExample` 已经接好了。

---

## 10. Pedro Pathing：路径跟随

[Pedro Pathing](https://pedropathing.com) 是成熟的开源路径跟随库——可以让机器人**沿平滑曲线**自动跑，比我们自己的点到点 `MoveToPosition` 更快更准、还能纠偏。**它和我们现有代码不冲突**：Pedro 管自动里的复杂路径，TeleOp / 命令框架 / 简单点到点照常用我们这套。

> ⚠️ **验证说明**：Pedro API 已纳入 Gradle 编译验证，但路径常数仍只能在真车上标定。

### 已经帮你做好的
- [`TeamCode/build.gradle`](build.gradle)：加了 Pedro maven 源 + 依赖 `com.pedropathing:ftc:2.1.2`、`com.pedropathing:telemetry:1.0.0`、`com.bylazar:fullpanels:1.0.12`。
- [`build.common.gradle`](build.common.gradle)：`compileSdkVersion` 30 → 34（Pedro 2.x 要求）。
- [`pedroPathing/Constants.java`](pedroPathing/Constants.java) 将四个驱动电机、两个定位轮和 Hub IMU 接入 `FollowerBuilder`；[`pedroPathing/Tuning.java`](pedroPathing/Tuning.java) 是与 2.1.2 对齐的官方标定套件。

> Pedro 与本项目横移坐标符号不同，适配层会转换横移轮的方向。
> 路径/位姿在两套代码间传递时使用 `PoseCoordinates`：本项目 `+Y=右`，Pedro `+Y=左`，因此 Y 会取反。

### 你要在 Android Studio + 机器上做的
1. **Gradle sync**（蓝条点 "Sync Now"）并使用 Java 17；确认 `compileSdk 34` 生效。
2. **上车标定**（必须有机器人）：部署后跑 **"Tuning"** OpMode，照官方 [tuning 文档](https://pedropathing.com/docs/pathing/tuning) 标：定位器 → 前进/横移刻度、IMU 航向 → 跟随器 PID。端口名、方向和安装偏移都从共享 `Constants` 读取。跑 Offsets Tuner 时先把两个偏移设为 0，选中测试后原地逆时针转 180°，再把显示的英寸数填回。

### 示例自动（配置标好后，存成 `pedroPathing/PedroAutoExample.java`）
```java
package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "Pedro Auto Example", group = "Auto")
public class PedroAutoExample extends LinearOpMode {
    private Follower follower;
    private final Pose startPose = new Pose(0, 0, Math.toRadians(0));
    private final Pose endPose = new Pose(24, 24, Math.toRadians(90));

    @Override
    public void runOpMode() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startPose);

        PathChain path = follower.pathBuilder()
                .addPath(new BezierLine(startPose, endPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), endPose.getHeading())
                .build();

        waitForStart();
        follower.followPath(path, true);

        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            telemetry.addData("x", follower.getPose().getX());
            telemetry.addData("y", follower.getPose().getY());
            telemetry.addData("heading", Math.toDegrees(follower.getPose().getHeading()));
            telemetry.update();
        }
    }
}
```

---

## 11. 跑测试

`TeamCode/src/test/java` 是**不需要硬件**的 JUnit 测试，覆盖输入处理、里程计、坐标旋转、自动 raw drive、命令调度重入和并行 requirement 冲突；原有 `LogicTests` / `SimulationTests` 也已接进这套测试。

使用 Java 17 运行：

```bash
./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
```

GitHub Actions 也会对每次 push / pull request 自动执行相同检查。

---

## 12. 常见问题 / 排错

| 症状 | 大概率原因 / 怎么修 |
|---|---|
| 推前进有的轮子往后转 / 原地打转 | 轮子方向反了 → `Calib: Motor Direction` 改 `*_REVERSED` |
| 车直行总往一边偏 | 某轮方向反，或某轮没接上；先过第 1 步标定 |
| 里程计 X/Y 方向反 | 调整相应的 `ODO_*_REVERSED` |
| 里程计走直线距离不准 | 核对 `ODO_TICKS_PER_REVOLUTION` 和 `ODO_WHEEL_DIAMETER` |
| 原地转向时 X/Y 漂移 | 实测 `ODO_FORWARD_Y_OFFSET` 和 `ODO_STRAFE_X_OFFSET` |
| 里程计 heading 方向或角度不对 | 核对 `IMU_LOGO_DIRECTION` 和 `IMU_USB_DIRECTION` |
| 场地相对方向不对 / 转着转着歪 | `IMU_LOGO/USB_DIRECTION` 错，或开局忘了 `imu.reset()` |
| 自动冲过头 / 到不了点 | 分别检查 `TRANSLATION_*` / `HEADING_*`：`KP` 太大→震荡，太小→响应慢 |
| 自动在终点反复抖 | 调 `POSITION_SETTLING_MS` / `POSITION_TOLERANCE` / `HEADING_TOLERANCE` |
| 按键一下触发好多次 | 用 `GamepadEx.wasJustPressed`（第 8 节），别直接读 `gamepad1.a` |
| Gradle sync 后仍报 `com.pedropathing` 找不到 | 检查 maven 源、依赖版本、`compileSdk 34`，再 sync；联网 |
| 编译报 `javax.swing` 之类 | 不该有了（Swing 模拟器已删）；清理重建 |

---

## 13. 词汇表

| 词 | 意思 |
|---|---|
| **OpMode** | 一个可在驱动站运行的程序（`@TeleOp` 手动 / `@Autonomous` 自动） |
| **TeleOp / Autonomous** | 比赛的手动赛段 / 自动赛段 |
| **mecanum（麦轮）** | 能横移的全向轮；四轮不同方向组合可前后/左右/旋转 |
| **strafe（横移）** | 不转头、整车左右平移 |
| **odometry（里程计）** | 靠轮子转动量推算机器人在场地上的位置 |
| **dead wheel（死轮）** | 不驱动、只用来测量的小轮（带编码器） |
| **IMU** | Hub 内置的陀螺仪，测机器人朝向 (heading) |
| **heading（航向）** | 机器人面朝的角度（逆时针为正） |
| **PID** | 闭环控制：根据误差自动调功率去够到目标 |
| **field-centric / robot-centric** | 摇杆方向相对"场地" / 相对"车头" |
| **slew rate** | 限制功率每秒最多变多少（防猛冲/打滑，不受循环频率影响） |
| **deadzone（死区）** | 摇杆轻微偏移忽略不计的范围 |
