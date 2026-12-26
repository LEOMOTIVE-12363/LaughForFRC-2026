# LaughForFRC-2026 · FRC 6303 LEOMOTIVE

FRC 手动代码：六轮差速 + Dumper（收球 / 发射）。Java + WPILib 2026 命令式框架 + Phoenix 6。底盘左右各一颗 Kraken X60；Dumper 为 intake X44、feed 主电机 X60、feed 从电机 X44、shooter X44，全部为 TalonFX。

```
src/main/java/frc/robot/
├── Main.java                    程序入口（不要改）
├── Robot.java                   生命周期，每 20ms 跑 CommandScheduler
├── RobotContainer.java          ★ 装配子系统 + 绑定按键 + 自动选择器
├── Constants.java               ★ 所有 CAN ID / 方向 / 速度 / PID 集中在这
├── Tunables.java                Elastic 面板可实时改的参数（四项持久化，其余重启回默认值）
├── auto/
│   ├── TrenchAutoPlan.java      Trench 吸球回场自动的路线几何与瞄准角（纯逻辑，有单测）
│   ├── RecordedPath.java        录制数据 + 存读 CSV + 插值
│   ├── PathRecorder.java        按一下开始录、再按一下存盘
│   ├── RecordedReplayPlayer.java 回放的决策：两条时间轴 + 等飞轮到速（有单测）
│   └── PlayRecordingCommand.java 回放命令，只负责掐时间、下发
├── commands/
│   └── AutoRoutines.java        自动的雏形，成套动作
├── dashboard/
│   └── DebugDashboard.java      Elastic 调试面板的数据源（第 8 节）
└── subsystems/
    ├── DriveSubsystem.java      差速驱动 + 编码器距离/角度闭环
    ├── DumperSubsystem.java     intake + 2 feed + 主 roller（板载速度环）
    └── FeedGate.java            一发球的送球决策：到速锁存 + 反卡球（有单测）
```

`src/main/deploy/elastic-layout-1225.json` 是仓库自带的 Elastic 单页布局：`Main` 页签包含软件
E-Stop / A-Stop、反卡球、自动程序（含四套 Trench 自动）、方向、距离、手动 / 自动转速，以及
左右里程与飞轮到速只读指示（第 8 节）。

---

## 1. 怎么并进你的项目（5 步）

1. 打开 WPILib VS Code → `WPILib: Create a New Project` → 模板选 **Java** → 填队号 → 生成。
2. **加 Phoenix 6 库**：命令面板 `WPILib: Manage Vendor Libraries` → `Install new libraries (online)` → 粘贴
   `https://maven.ctr-electronics.com/release/com/ctre/phoenix6/latest/Phoenix6-frc2026-latest.json`
   （2027 换成对应年份的 json）。
3. 把本目录下的 `src/main/java/frc/robot/` **整个覆盖**到新项目里（`Main.java` 直接覆盖，没问题）。
   `src/test/java` 下的单测可以一起拷过去。想要现成的 Elastic 面板，把
   `src/main/deploy/elastic-layout-1225.json` 也按同样的路径拷过去（第 8 节）。
4. 打开 `Constants.java`，按你的实际接线改 **CAN ID** 和 **方向**（见第 3 节）。
5. `./gradlew build` 先确认能编译、单测能过（`./gradlew test` 单独跑单测），再 `./gradlew deploy` 部署。

> 如果 `./gradlew` 报 `finallyDo` 参数不匹配（旧版本 WPILib 没有 `finallyDo(Runnable)` 这个重载），
> 把 `DumperSubsystem.java`、`DriveSubsystem.java` 里的 `.finallyDo(x)`
> 改成 `.finallyDo(true, x)` 即可。

---

## 2. 按键（GameSir T3 Pro，port 0）

只针对 T3 Pro。在 Elastic `Main` 页签的 `T3 Pro Layout` 选择输入模式，默认 `XInput`，选择会持久化。
手柄用 XInput 时选 `XInput`，用 DS4 时选 `DS4`；非当前模式的按键会被屏蔽。

| 操作 | XInput | DS4 | 行为 |
|---|---|---|---|
| 驾驶 | 左摇杆 Y / 右摇杆 X | 同左 | 前后 / 转向，带死区 + 平方输入 |
| 收球 | 按住 **LT** | **L2** | **只转 intake**（出力按面板 IntakeDuty），feed 保持停止；发射 / 往回发射 / 吐球按住时让路，松开自动恢复 |
| 发射 | 按住 **RT** | **R2** | 主 roller 闭环加速 → **到速后** feed 才送球 |
| 预起速 | 按一下 **X** | **Square** | 切换开关：开启后飞轮保持空转，再按一次关闭 |
| 往回发射 | 按住 **RB** | **R1** | 飞轮用 `kEjectRps`，**到速后** feed 才送球 |
| 换头 | 按一下 **LB** | **L1** | 只翻转前进 / 后退，右推仍右转；再按一下翻回来 |
| 吐球 | 按住 **Y** | **Triangle** | intake + feed 同时反转；松手后停 intake + feed，预起速不变 |
| 应急全停 | **B** | **Circle** | 立即停底盘和全部机构并锁存为软件 E-Stop（同时关掉预起速）；按第 8 节的顺序复位前不会恢复输出 |
| 选自动 | **十字键 ← / ↑ / →** | 同左 | 选第 1 / 2 / 3 条自动（`/Recorder/Slot` 看当前槽位） |
| 录制 | 按一下 **↓** | 同左 | 开始 / 停止录制，整段存到当前这条 |
| 调试收球 | **A** | **Cross** | 收 0.4 秒后自动停（一个人也能测） |

**预起速和发射的配合**：X / Square 开启后，按 RT / R2 打完一发松手，飞轮会
**回落到怠速 `kPreSpinRps`**（当前 15 rps）继续空转而不是停转，下一发从怠速加速到 `kShooterRps`；
再按一次 X / Square 会真正停下来；B / Circle 则触发锁存式应急全停（Y / Triangle 吐球不影响预起速）。
怠速运行时在面板改 `IdleRps` 会立刻跟随新目标；正在发射或往回发射时按 X 不会掐断当前这一发，
松手后才按最新的预起速开关决定回到怠速还是停转。B / Circle 是应急全停，会立即结束当前发射。
不要为了缩短起转时间把 `kPreSpinRps` 设到接近甚至高于发射目标：它必须比每一个发射目标至少低一个
到速容差，否则预起速状态会被当成"已到速"，提前送球并可能导致 feed 堵转。

**反卡球（Elastic 上的 Anti-Jam 开关，默认关）**：关着时就是上面的时序——第一次到速后 feed 一直送球，
中途掉速也不停。打开后多两道保护：飞轮还没到速时 feed 先**反转**，把球退离正在加速的飞轮
（出力 `kAntiJamFeedDuty`）；上过速之后再掉速就**停喂**，等飞轮回到速再接着送。往回发射（RB / R1）和
自动里的发射走的是同一个循环，开关同样生效；录制回放不受影响（它自己等速）。
球已经卡死了想马上吐出来，还是按 **Y / Triangle**。

**收球让路**：收球（LT / L2）给发射（RT / R2）、往回发射（RB / R1）、吐球（Y / Triangle）让路——
那三个按住时收球不转，松开之后只要 LT / L2 还按着，收球自动恢复，不用重按；
发射打到一半按下 LT / L2 也不会打断发射。按过 B / Circle 之后要重新按 LT / L2 才会收球。

**换头（LB / L1）**：按一下，前进 / 后退相对车体翻转，等同于驾驶员站到车的另一头；
**转向只跟驾驶员左右手有关，不跟着取反**：以 shooter 为头或以 intake 为头，右推右摇杆都是车体顺时针右转，
左推都是逆时针左转。再按一下翻回来。当前状态在 Elastic 的 `/Drive/Flipped` 里可见。**每次 teleop 开始会自动复位成正向**，
避免上一局忘了翻回来、下一局一推杆就倒着冲出去。

---

## 3. 必须按实际硬件改的常量

```java
// Constants.Drive
kLeftMotorId / kRightMotorId      // CAN ID
kLeftInverted / kRightInverted    // 推摇杆前进却后退 -> 反过来
kInvertTurn                      // 左右转反了 -> true（自动的转向也跟着镜像）

// Constants.Dumper
kIntakeId / kFeedLeaderId / kFeedFollowerId / kShooterId  // 当前为 3 / 4 / 5 / 6
kIntake/kShooter/feedFollower = Kraken X44；feedLeader(CAN 4) = Kraken X60  // 2026-12-26 硬件
kIntakeInverted / kFeedLeaderInverted / kShooterInverted  // 当前 shooter = true
kFeedFollowerOpposed              // X44 follower 相对 X60 leader 同向 -> false（当前）；镜像安装才用 true
kShooterGearRatio                 // 电机转 N 圈 roller 转 1 圈就填 N；留 1.0 也能用，见下面的说明
kShooterRps                       // 正常发射，打靶定出来的目标转速

// 往回发射（独立于正常发射的一套参数）
kEjectRps                         // eject 飞轮转速，通常比 kShooterRps 低 10~30
kEjectFeedDuty                    // eject 时 feed 出力
kEjectIntakeDuty                  // eject 时 intake 出力，正常保持 0

// 反卡球（Elastic 上的 Anti-Jam 开关）与面板转速输入
kAntiJamFeedDuty                  // 反卡球打开、还没到速时 feed 的反转出力（负值）；没有实车依据，上车再调
kShooterMinRps / kShooterMaxRps   // 飞轮目标转速输入的范围，越界的值会被夹回来
kFeedDuty / kEjectFeedDuty        // 正常 / 往回发射时 feed 出力；堵转调参当前 0.70 / 0.55
kPreSpinRps                       // 怠速必须低于各发射目标减到速容差；当前 15 rps

// Constants.Drive（自动要用）
kDriveGearRatio / kWheelDiameterMeters   // 距离换算，必须标定
kTrackWidthMeters                        // 原地转向的角度换算
kAutoKp / kAutoKi / kAutoToleranceMeters // 位置环
kAutoMoveTimeoutSec                      // 走一段距离 / 原地转向的最长时间（默认 8 秒）
```

**eject 和正常发射的关系**：同一个出口、同一套"上速 → 锁存 → 送球"逻辑，
只有目标转速和 feed 出力不同。所以你只要打靶测出 `kEjectRps`，
其余不用动；它同样会等飞轮到速才送球，打不准是转速没调对，不是逻辑问题。

**`kShooterGearRatio` 可以先不管**：它只用来换算速度反馈。留 1.0 的时候，`kShooterRps`、
`kPreSpinRps`、`kEjectRps` 和 `kShooterKv` 都是电机侧的数值，互相一致，直接打靶就行。
真填了减速比 N，这几个转速要改成机构侧的（除以 N），`kShooterKv`、`kShooterKp` 乘 N，再重新打靶。

**方向怎么快速判断**：把机器人架起来（轮子离地、机构空载），在 Driver Station 的
Test 模式里给单颗电机 +0.1 输出，看转向是否符合"收球往里、发射往外"。这一步花 10 分钟，
能省掉后面两小时的抓狂。

---

## 4. 速度环是怎么写的

主 roller 用 TalonFX **板载** `VelocityVoltage`，不在 roboRIO 上跑 PID：

```java
config.Slot0.kS = 0.15;   // 起转死区补偿（伏特）
config.Slot0.kV = 0.093;  // 12V / 空载最高转速(rps)，Kraken X44 约 129 rps
config.Slot0.kP = 0.35;   // 只留 P 修残差，先不要 I 和 D
config.Feedback.SensorToMechanismRatio = kShooterGearRatio;

m_shooter.setControl(m_velocity.withVelocity(targetRps));  // 单位：转/秒
```

**为什么先 kV 再 kP**：kV 是"维持这个转速需要多少伏"，是物理必然；kP 只负责补
摩擦、电压跌落这些残差。只调 kP 不设 kV，转速会随电池电压一路往下掉。

**调参顺序**：
1. `kS = 0, kV = 0, kP = 0` → 用 `DutyCycleOut` 给 12V，读 `getVelocity()` 的最高值，
   得到 `kV = 12 / 最高转速`。
2. 从 0 慢慢加电压，找到"刚好开始转"的电压值 → 填 `kS`。
3. 填上 kS/kV，给目标转速，看 `/Dumper/ShooterRps` 的曲线：
   - 稳态偏低 → 加 kP
   - 来回振荡 → 减 kP
   - 起转冲过头 → 加 kD 或降 kP
4. 每次只改一个参数，改完记下来（写进仓库的 `docs/tuning.md`）。

**遥测**：代码已经发布到 NT4 的 `/Dumper/ShooterRps`、`/Dumper/ShooterTargetRps`、
`/Dumper/ShooterAtSpeed`，在 Elastic 或 AdvantageScope 里拖出来就能看。

---

## 5. 调试顺序（照这个来，别跳）

1. **架空**：机器人上架子，轮子离地。
2. **只测底盘**：前进、后退、左转、右转，四个方向都对，再下地。
3. **单独测 intake**：按住 LT，确认 roller 往"吞球"方向转，且球能进去。
4. **单独测 feed**：确认 X60 leader 与 X44 follower 是同向送球（`kFeedFollowerOpposed` 对不对）。
   Follower 是开环跟随 leader 的占空比，不是独立速度环；两种电机空载转速不同，若刚性同轴注意是否互相拖拽/顶牛。
5. **单独测主 roller**：按住 RT（或先按 X 预起速），看转速能不能稳定在 `kShooterRps` 附近。
6. **合起来打靶**：按住 RT，注意听"先上速、再送球"的节奏；如果球被压扁/卡住，
   把 `kFeedDuty` 从 0.95 降到 0.7 试，或者在 Elastic 上打开 Anti-Jam（第 8 节）。
7. **下地整机**：先低速（`kMaxOutput = 0.5`）跑一遍，再恢复。

---

## 6. 自动：雏形怎么用

自动代码分三层，改的时候只动最上面一层：

| 层 | 文件 | 你现在要改什么 |
|---|---|---|
| 套路（做哪几件事） | `commands/AutoRoutines.java` | ★ 改距离、改顺序、加动作 |
| 底层动作（怎么走） | `DriveSubsystem` 的 `driveDistance` / `turnInPlace` | 一般不用动 |
| 参数（走多准） | `Constants.Drive` 的距离/角度/增益 | 标定一次就行 |

走一段距离、原地转向各有一个超时兜底（`kAutoMoveTimeoutSec`，默认 8 秒）：被挡住或到不了设定点就停下，
接着跑后面的动作，不会让整段自动挂死。

`kDriveGearRatio` 还是占位值 1.0 的时候，第一次跑距离 / 角度类自动，Driver Station 会报一次警告
提醒标定；不想标定就用 `Recorded (D-pad)`。

**在 Elastic 里选自动**：打开布局的 `Main` 页签，在 `Auto Selector` 里选，默认是 `None`。
比赛时只有被选中的那个会跑。`Auto Drive Direction` 可选 `Forward` / `Backward`，默认 `Backward`；
`Auto Drive Distance (m)` 可选 0 ~ 1.8 米，步进 0.1 米。距离和方向在执行时读取，用于
`Drive + Shoot` 和 `Drive + Intake`，不影响固定标定路线、四套 `Trench-*` 自动或录制回放。

**内置的几套**：

- `Recorded (D-pad)` —— **免标定的那条路**，跑十字键选中的那一条，见第 7 节
- `Drive Test (2m / 90deg / 1m)` —— 量距离和角度准不准（要标定时才用）
- `Shoot Only` —— 原地以自动专用转速发射
- `Drive + Shoot` —— 预起速 + 按选定方向和距离行驶 + 以自动专用转速发射
- `Drive + Intake` —— 按选定方向和距离边走边吸（演示 `raceWith` 并行）
- `Trench-Bump Left` / `Trench-Bump Right` —— 外侧 Trench 出去吸球，从同侧 Bump 开回来再射 Hub
- `Trench-Trench Left` / `Trench-Trench Right` —— 外侧 Trench 出去吸球，从同侧 Trench 穿回来再射 Hub

自动发射转速由 `Auto Shooter Target Speed (RPS)` 独立设置，默认 65 rps；手动 `NormalRps`
不影响自动发射。带发射的各套自动（`Shoot Only`、`Drive + Shoot`、四套 `Trench-*`）共用发射时间窗
`kShotWindowSec`（`AutoRoutines.java`，默认 2 秒）：发射命令自己不会结束，窗口一到就停。
球还没出去就停了就加长，球出去了还在空转就缩短。`Drive + Shoot` 和四套 `Trench-*` 还会从发车起
打开预起速（怠速 `preSpinRps`），发射前 feed 由同一套 `FeedGate` 到速逻辑控制，Elastic 的 Anti-Jam 开关同样生效。

**底盘在自动里的行为**：手柄驾驶是底盘的默认命令，只在 teleop 输出。自动选 `None` 或
`Shoot Only` 时、以及自动结束后，底盘保持停止，不读摇杆、不会自己乱跑
（该停止行为由另一个任务实现）。

**距离上限的依据**：2026 Game Manual 给出的 Hub 中心距 Alliance Wall 为 158.6 in，Hub 深
47 in，所以 Hub 背面距墙 `(158.6 − 47/2) × 0.0254 = 3.43154 m`。按 R104 的 110 in
最大 ROBOT PERIMETER、R101 的周长不含保险杠，以及 R403 的每侧保险杠最多外伸 4 in，
最大含保险杠车长按 `55 + 2×4 = 63 in` 计。贴着 Hub 背面沿无 Tower 路线倒退时，车轮位移
几何上界为 `(135.1 − 63) × 0.0254 = 1.83134 m`，面板向下取 1.8 m。这是缺少实车车长时
按最大合法车长得到的保守上限；实车距离仍要标定并低速验证。

### Trench 吸球 + 回场发射自动（Trench-Bump / Trench-Trench，左右可选）

在 Elastic `Auto Selector` 里直接选这四个选项之一（就在原下拉框里，不用额外加下拉框）：

| 选项名 | 出发路线 | 中间吸球 | 回联盟区路线 | 最后发射 |
|---|---|---|---|---|
| `Trench-Bump Left` | 左外侧 Trench | 朝场心边开边吸 | 同侧 Bump（翻越坡道） | 过起始线后 shooter 对准 Hub |
| `Trench-Bump Right` | 右外侧 Trench | 朝场心边开边吸（镜像） | 同侧 Bump（翻越坡道） | 同上 |
| `Trench-Trench Left` | 左外侧 Trench | 朝场心边开边吸 | 同侧 Trench（横臂下穿过） | 同上 |
| `Trench-Trench Right` | 右外侧 Trench | 朝场心边开边吸（镜像） | 同侧 Trench（横臂下穿过） | 同上 |

#### 发车摆放（必须按这个摆）

1. **位置在起始线后缘**：前（intake 侧）保险杠贴近 **Robot Starting Line**（Alliance Zone 边界、
   位于 Trench / Bump / Hub 靠 Alliance Wall 一侧前方的联盟色线；按 2026 Game Manual §5.3，Alliance Zone
   深 158.6 in = 4.029 m）。默认代码按前保险杠离线后方 5 cm 计算（`kStartBumperBehindLineMeters`），
   贴线发车就把这个常量改成 `0`。
2. **朝向 intake 朝 neutral zone**：车头 intake 正对 neutral zone（不是朝着 Hub），车尾 shooter 朝向
   Alliance Wall 一侧。本车 intake 在车头、shooter 在车尾（相差 180°），固定 hood 没有角度调节。
3. **横向在场地最外边缘（贴护栏一侧的外侧 Trench 口）**：左选项摆在场地最左外侧左 Trench 口，
   右选项摆在场地最右外侧右 Trench 口；车中心默认对准 Trench 净宽开口中心（距护栏约 0.631 m），
   **整车都在外侧 Trench 走廊内，不要摆在 Trench 和 Hub 中间的 Bump 位置上发车**。
4. **左 / 右的含义与红蓝通用**：左 / 右以发车时面对 neutral zone 的左手 / 右手边为准（站在本联盟
   Alliance Wall 后往外看，左就是左边、右就是右边）。所有步骤都是相对距离和相对转角，因此红方、蓝方
   用同一套选项，代码不需要查联盟颜色。

#### 动作顺序（以左侧为例，右侧左右镜像）

`TrenchAutoPlan`（`auto/TrenchAutoPlan.java`，纯逻辑无硬件依赖）把路线拆成 `driveSteps()` 和最后的
`aimTurnDegrees()`：

1. **穿 Trench 出去**：直行 `driveDistance` 穿所选外侧 Trench 进入 neutral zone，直到车尾保险杠也离开
   障碍带远边（远边约 X = 5.22 m，再留 `kExitMarginMeters` = 0.30 m 余量）。
2. **朝场心转向并吸球**：因为 Trench 中心距护栏只有 0.631 m，原地直接转 90° 车尾角会扫护栏，所以先转
   `kIntakeNudgeTurnDeg`（默认 15°，左侧为右转），再 `raceWith(intakeCommand())` 开 intake 前进
   `kIntakeNudgeMeters`（默认 0.6 m）远离护栏并顺路吸球，然后补转剩下 75° 凑成朝场心的 90°。
3. **继续吸球横移**：`raceWith(intakeCommand())` 沿场心方向直行横移（`raceWith` 保证这段走完 intake 自动停，
   不会把自动挂死）。
   - `Trench-Bump`：从 Trench 中心线起的总向内横移为 `kIntakeDistanceBumpReturnMeters`
     （默认 `2.25 − 0.6312 ≈ 1.62 m`，正好落到同侧 Bump 坡道中心线附近）。随后再转 90°（左侧即**再右转 90°**）
     让车头朝 Alliance Wall、车尾 shooter 朝 neutral zone，直开翻越同侧 Bump 坡道回场。Bump 是约 6.5 英寸高的
     实心坡道，只能开上去翻过去，不能从底下穿。
   - `Trench-Trench`：从 Trench 中心线起往场心吸球横移 `kIntakeDistanceTrenchReturnMeters`（默认 0.9 m），
     然后转 180° 面朝外侧、横退回离 Trench 中心线 `kTrenchReturnLaneOffsetMeters`（默认 0.14 m）的位置，
     再转 90° 摆正车头朝 Alliance Wall，直穿同侧 Trench 回来（Trench 横臂净高约 22.25 英寸，确认实车高度能过）。
4. **过线后瞄准并发射**：回来这段直行结束时，整车连同车尾保险杠都在起始线后方（默认离线内 0.30 m，
   `kShootLineClearanceMeters`）。随后原地执行 `aimTurnDegrees()`：按当前回场位置与 Hub 顶部开口水平中心
   （X 取 Hub 前后两面 AprilTag 中点约 4.612 m，Y 取场地宽中点）用 `atan2` 自动算出转角，把**车尾 shooter**
   转到正对 Hub（默认 Bump 版约 ±51°，Trench 版约 ±66°；左右镜像正负相反），然后执行 `autoShootCommand()`
   发射 `kShotWindowSec`（2 秒）并全部停机。`finallyDo` 保证中途取消 / A-Stop / 超时也会停机构和底盘。

#### 时序预算与参数表

| 阶段 | 超时 | 说明 |
|---|---|---|
| 发射前行驶 / 吸球 / 对齐（`driveSteps()`） | `Constants.AutoTrench.kDrivePhaseTimeoutSec` = **10.0 s** | 整段共享一个总超时，超时后仍接着瞄准发射 |
| 最后对 Hub 瞄准转向（`turnInPlace(aimTurnDegrees)`） | `Constants.AutoTrench.kAimTurnTimeoutSec` = **2.0 s** | 单独计时，不被前面行驶超时吃掉 |
| 发射窗口（`autoShootCommand`） | `kShotWindowSec` = **2.0 s** | 与现有带发射自动共用，含从怠速拉到发射转速 |

三段上限相加 **14.0 s < 15 s** 自动阶段，留 1 秒余量。每个 `driveDistance` / `turnInPlace` 自身仍有
`Constants.Drive.kAutoMoveTimeoutSec`（默认 8 s）兜底，但会被外层 10 s / 2 s 总超时提前截断。

路线常量全部集中在 `Constants.AutoTrench`：

| 常量 | 默认值 | 来源 / 性质 |
|---|---|---|
| `kFieldWidthMeters` | 8.043 | AndyMark 场地宽（WPILib `2026-rebuilt-andymark.json`；Welded 为 8.069，差 2.6 cm） |
| `kStartingLineXMeters` | `158.6 * 0.0254` ≈ 4.029 | 手册 §5.3 Alliance Zone 深度 = Robot Starting Line 位置 |
| `kStripDepthMeters` | `47.0 * 0.0254` ≈ 1.194 | 手册 Hub / Trench 深度 47 in，用于估算障碍带远边 |
| `kTrenchCenterFromGuardrailMeters` | 0.6312 | AndyMark Trench AprilTag Y（净宽 50.34 in 开口中心） |
| `kBumpCenterFromGuardrailMeters` | 2.25 | 官方场地渲染图量得坡道面约 1.28~3.21 m 的中心，建议卷尺复核 |
| `kHubTargetXMeters` | `(4.0079 + 5.2152) / 2` ≈ 4.612 | AndyMark Hub 前后两面 AprilTag X 中点（顶部开口参考点） |
| `kRobotHalfLengthMeters` | 0.55 | **假设占位值**：沿 intake→shooter 轴保险杠半长，实车未提供，量完改实测一半 |
| `kStartBumperBehindLineMeters` | 0.05 | 发车前保险杠在起始线后方的距离（贴线改 0） |
| `kExitMarginMeters` | 0.30 | 出 Trench 车尾再离远边的余量 |
| `kIntakeNudgeTurnDeg` / `kIntakeNudgeMeters` | 15° / 0.60 m | 防扫护栏的小角度预转与吸球前挪 |
| `kIntakeDistanceBumpReturnMeters` | ≈ 1.62 m | Bump 返回总向内横移量（改了之后落点偏离 Bump 中心，但瞄准角会自动重算） |
| `kIntakeDistanceTrenchReturnMeters` | 0.90 m | Trench 返回往场心吸球的横移量 |
| `kTrenchReturnLaneOffsetMeters` | 0.14 m | Trench 返回直穿车中心相对 Trench 中心的内偏（兼顾护栏转向余量与 Trench 净宽） |
| `kShootLineClearanceMeters` | 0.30 m | 回来车尾越过起始线进入联盟区的距离 |
| `kDrivePhaseTimeoutSec` / `kAimTurnTimeoutSec` | 10.0 s / 2.0 s | 行驶与瞄准超时预算（时序初始值，待实车确认） |

**使用前提与限制（重要）**：

- **必须先标定底盘**：`kDriveGearRatio` 目前仍是占位 `1.0`、`kTrackWidthMeters` 是占位 `0.60 m`。不标定
  减速比和轮距，上面所有距离和转角都会差好几倍。先按本节「标定」流程跑 `Drive Test` 校准，再试这四个自动。
- **占位半车长**：`kRobotHalfLengthMeters = 0.55 m` 是假设值；量好实车含保险杠车长后改成实测一半。
  单测 `TrenchAutoPlanTest` 里用的碰撞检查半宽 `TEST_HALF_WIDTH_M = 0.43 m` 也是假设值，实车宽度不同就同步改
  它并确认走廊间隙断言仍通过。
- **纯编码器死推算，无陀螺仪纠偏**：直行不纠航向，翻车 / 被撞 / 翻越 Bump 打滑或爬上爬下都会带来里程误差；
  从 Trench 直穿回来还是翻越 Bump 回来哪个更稳，以场地实跑为准。本套自动目前**只经过本机编译、几何单测与
  代码走查，未实车验证**，第一次上车请架空核对方向、再空旷场地低速试跑，手放在 A-Stop / Disable 旁。
- 自动发射目标转速 ≤ 0 时，这四个选项在发射启动时同样会报一次 Driver Station 警告并且不送球。

### 标定（不标定自动一定不准）

0. 先把 `kDriveGearRatio` 填成减速箱的真实传动比（六轮常见 6~10，**留 1.0 会只走 1/N**），
   轮径按实际量的填。
1. 跑 `Drive Test`，用卷尺量实际走了多远。
2. 实际距离 / 代码距离 = 修正系数。比如代码写 2 米、实际走了 1.8 米，
   就把 `kDriveGearRatio` 乘 2/1.8，或者把 `kWheelDiameterMeters` 按同比例调。
3. 转 90 度实际只转了 70 度 → 把 `kTrackWidthMeters` 按 90/70 调大。
   打滑是主要原因，不用怀疑代码。

调试时盯 `/Drive/LeftMeters`、`/Drive/RightMeters` 两个数：**它们应该一起增长**。
如果一边正一边负，说明某一侧电机方向反了（`kRightInverted`），自动会原地打转。

### 加自己的自动

```java
public Command myAuto() {
  return Commands.sequence(
      m_drive.driveDistance(1.2),
      m_drive.turnInPlace(-45),        // 负值 = 左转
      m_dumper.shootCommand().withTimeout(2.0),
      m_drive.driveDistance(0.8))
    .withName("Auto/MyAuto");
}
```

然后在 `RobotContainer.configureAutoChooser()` 里加一行 `addOption`。

**以后的升级路径**：距离+角度足够应付"起点固定"的自动；需要走曲线、连续路径时，
再接 PathPlanner，把 `m_drive` 的 `driveDistance` 换成 `AutoBuilder.followPath(...)` 即可。

---

## 7. 免标定方案：开一段就是自动（整段录制）

不想标定减速比、轮径的时候用这个。原理很朴素：**录下手动开时各机构真正的输出，自动时原样重放**。
因为录的是"已经算好的输出"，所以完全不需要知道轮子多大、减速比多少。

**录的是整段动作**：底盘左右输出、intake、feed、飞轮目标转速，全都记进同一条时间轴。
所以"走 → 停 → 打 → 走 → 吸球 → 走 → 打"这种完整流程，**一次录完就行**，不用拆分。

### 用法（四步）

1. 用**十字键 ← / ↑ / →** 选第 1 / 2 / 3 条（`/Recorder/Slot` 显示当前是第几条）。
2. teleop 里按一下 **↓** 开始录（`/Recorder/Recording` 变 true）。
3. 像平时一样把整套动作做一遍：开车、吸球、发射……**最多 13 秒**，到上限会自动停止并保存
   （控制台有提示，上限怎么来的见下面的「时长预算」）。
4. 再按一下 **↓** 存盘，控制台打印 `已保存槽位 N：帧数 / 时长`。

同一条重复录会直接覆盖，可以反复调（先写临时文件、再原子替换，写盘时断电也不会把上一条弄坏）。

然后到 Elastic 的 `Auto Selector` 里选 **`Recorded (D-pad)`**，进自动按 enable，
就会跑十字键当前选中的那一条。

**不用重启**：文件是每次自动开始时现读的，录完直接进自动即可。

### 发射时序不会被"录死"

录进文件的是**飞轮目标转速**（rps），不是占空比。回放时：

- 飞轮仍然走速度环，自动把转速维持住；
- **每一发**送球之前都会等一次"到速"（`kShooterToleranceRps`）：录像里飞轮目标每往上跳一次
  （比如 怠速 → 发射）就重新等，开着预起速录的也一样；最多等 `kRecordedSpinUpTimeoutSec`
  （默认 2.0 秒），超时就放行，不让整段卡死；
- 等速的那几拍，**机构的时间轴原地等**（底盘照常按原时间轴走），到速之后这一发从头完整放出来，
  不会只剩尾巴。

所以电池弱、飞轮起转慢的时候，程序会自动多等一会儿再喂球，不会打软、也不会漏送。
觉得还容易打软，就把 `kRecordedSpinUpTimeoutSec` 调大（比如 2.5）。

这套逻辑在 `auto/RecordedReplayPlayer.java`，是纯逻辑，`./gradlew test` 里有它的单测
（电量足、弱电量、预起速、超时等场景）。

### 文件在哪

| 位置 | 用途 |
|---|---|
| `/home/lvuser/auto_recording_1/2/3.csv`（roboRIO） | 机器人上录的，重启不丢，重新刷机才没 |
| `src/main/deploy/auto_recording_1/2/3.csv` | 想进 git 就放这，**优先级更高**（文件是空的或读不出来时，退回用机器人上那份） |

两份都没有、读不出来、或者文件里一帧都没有时，Driver Station 会报一条警告，回放命令直接结束、机器人不动。

CSV 每行 6 列：`t,left,right,intake,feed,shooter`。读盘按不可信输入处理：坏行、NaN / 无穷大、
超出 `[-1, 1]` 的底盘或机构占空比、不在 `0 ~ kShooterMaxRps` 的飞轮目标、负时间或倒流 / 重复的
时间戳都会整行跳过；时间从首个有效帧归零。旧格式缺的列仍按 0 处理，合法的负占空比（吐球反转）
照常回放。

仿真是桌面环境，录制文件会落在项目根目录，方便你在没有机器人时先把流程跑通。
注意本仓库的 `build.gradle` 目前是 `includeDesktopSupport = false`，Gradle 里**没有**
`simulateJava` 任务；要仿真得先把它改成 `true`。

想把录好的路径存进仓库：用 WinSCP / FileZilla 连 `10.TE.AM.2`（用户名 `lvuser`、密码空），
把文件拷到 `src/main/deploy/`，提交。以后部署代码就自动带着这条路径。

### 时长预算

自动阶段只有 15 秒，所以录制到上限会自动停止并保存。上限默认 13 秒 = 15 秒自动阶段 − 2 秒等速余量
（`PathRecorder` 里的 `kMaxRecordSeconds`，跟着 `kRecordedSpinUpTimeoutSec` 走）。
留这段余量是因为回放时等飞轮到速的那几拍不计入录像时长：录满上限，再等一次最长的到速，
也还能在 15 秒内放完。录像里发射次数越多、等速累计越久，回放就越长，所以发射多的套路别录太满。

录的时候**一次做完**，中间不要停太久——停着的时间也会被录进去。

### 它的边界（重要）

- **开环**：电量低、地面不同、轮胎磨损，轨迹都会偏。同一天、同一块电池、同一块场地最准。
- **不会纠偏**：走歪了不会自己回来——录的就是"当时歪着走"的输出。
- **机构动作也一起重放**：录像里按过的收球、发射、吐球都会照做。LB 换头不用管：录的是翻转之后
  真正下发给电机的左右输出，回放时原样输出。

需要真正稳定、能自我纠偏的自动时，再加 Pigeon 2 做航向闭环，或者上 PathPlanner。

---

## 8. Elastic 调试面板

数据由 `dashboard/DebugDashboard.java` 发布，全部在 `/Dashboard` 下面。
Elastic 里点右上角 **Add widget**，选好类型后把下面的 key 填进 topic 就行。

### 只读：转速与状态

| NT key | 内容 | 建议 widget |
|---|---|---|
| `/Dashboard/Intake/RPS` | intake 实测转速 | `Large Text Display` |
| `/Dashboard/Feed/RPS` | feed 实测转速 | `Large Text Display` |
| `/Dashboard/Shooter/RPS` | 飞轮实测转速 | `Large Text Display`（或 `Graph` 看曲线） |
| `/Dashboard/Shooter/TargetRps` | 当前目标转速 | `Large Text Display` |
| `/Dashboard/Shooter/ErrorRps` | 目标 − 实测 | `Large Text Display` |
| `/Dashboard/Shooter/AtSpeed` | 是否到速 | `Boolean Box` |
| `/Dashboard/Drive/Flipped` | 是否换头 | `Boolean Box` |
| `/Dashboard/Auto/Slot` | 当前第几条自动 | `Large Text Display` |

> **只读显示别用 `Text Display`**：按 Elastic `v2026.1.1` 源码核对，`Text Display` 即使关掉提交按钮仍是
> 可按回车往 topic 回写的输入框，只适合可写 setpoint；只读遥测请用 `Large Text Display`（纯 `Text` 展示）。
> `/Drive/LeftMeters` 与 `/Drive/RightMeters`（`/Drive` 下只读里程）建议用 `Large Text Display`。
| `/Dashboard/Auto/Recording` | 是否在录 | `Boolean Box` |

### 电机遥测与故障判别（/Drive 与 /Dumper，只读）

两个子系统把每颗电机的请求输出、电压、电流和 CAN 连接状态直接发到 NT（不经
DebugDashboard；单位 V / A，电流按 20 Hz 更新，电压按 Phoenix 默认 100 Hz）。
和第 3 节「必须按实际硬件改的常量」配合，用来快速区分「软件没输出」、
「电气没供上电」和「机械卡住」三类问题。

| NT key | 内容 |
|---|---|
| `/Drive/LeftOutput` / `/Drive/RightOutput` | 左右底盘最近一次请求输出（-1 ~ 1） |
| `/Drive/LeftVoltage` / `/Drive/RightVoltage` | 左右底盘电机电压 |
| `/Drive/LeftSupplyCurrent` / `/Drive/RightSupplyCurrent` | 左右底盘供电电流 |
| `/Drive/LeftStatorCurrent` / `/Drive/RightStatorCurrent` | 左右底盘定子电流 |
| `/Drive/LeftConnected` / `/Drive/RightConnected` | 左右底盘 CAN 连接 |
| `/Dumper/FeedDuty` | 两颗 feed 的请求 duty（leader 的请求值代表本组；注意与可改参数 `/Dashboard/Dumper/FeedDuty` 不同） |
| `/Dumper/FeedLeaderVoltage` / `/Dumper/FeedFollowerVoltage` | 两颗 feed 各自电压 |
| `/Dumper/FeedLeaderSupplyCurrent` / `/Dumper/FeedFollowerSupplyCurrent` | 两颗 feed 各自供电电流 |
| `/Dumper/FeedLeaderStatorCurrent` / `/Dumper/FeedFollowerStatorCurrent` | 两颗 feed 各自定子电流 |
| `/Dumper/FeedLeaderConnected` / `/Dumper/FeedFollowerConnected` | 两颗 feed 各自 CAN 连接 |
| `/Dumper/ShooterVoltage` / `/Dumper/ShooterSupplyCurrent` | 发射轮电压 / 供电电流 |
| `/Dumper/ShooterStatorCurrent` / `/Dumper/ShooterConnected` | 发射轮定子电流 / CAN 连接 |

**判别表**（`Connected` 超过 0.5 秒没收到设备心跳就会报 false）：

| 观察 | 结论 |
|---|---|
| `Connected` = false | CAN 断链：查 CAN 线、ID 冲突，或该电机没上电；输出照发，但电机不会动 |
| 请求输出 ≠ 0 且 `Voltage` ≈ 0 | 输出没到电机：查电池 / 主断路器、使能状态和电机控制器 |
| 请求输出 ≠ 0、`Voltage` ≈ 电池电压、机构不动 | 机械问题：堵转 / 卡球 / 传动脱开；对照电流确认 |
| `SupplyCurrent` / `StatorCurrent` 持续顶到限流值 | 堵转或摩擦过大，先查机械卡球；feed 主从的定子/供电限流已按实车要求关闭，没有电流封顶，持续堵转会快速过热或拉低电池电压 |
| 电压正常但 `ShooterRps` 不涨 | 编码器 / 速度环问题（gear ratio、接线、增益） |

每颗电机的 `getConfigurator().apply(...)` 都会检查状态码，失败时 Driver Station 报
error（带电机名和状态码）；`Shoot Only`、`Drive + Shoot` 和四套 `Trench-*` 自动的发射启动时若
`Auto Shooter Target Speed` ≤ 0，会报一次警告：shooter 与 feed 都不会有输出。

### 可改：面板上直接调

距离用 **Number Slider**，转速用带提交按钮的 **Text Display** 数字输入框；调整后**下一轮循环就生效**，不用重新部署。

| NT key | 内容 | 范围 | 重启后 |
|---|---|---|---|
| `/Dashboard/Shooter/Setpoint/NormalRps` | 手动正常发射的飞轮目标转速 | 0 ~ 120 | **保留** |
| `/Dashboard/Shooter/AntiJam` | 反卡球开关（默认关） | 开 / 关 | **保留** |
| `/Dashboard/Auto/Setpoint/ShooterRps` | 固定自动的独立飞轮目标转速 | 0 ~ 120 | **保留** |
| `/Dashboard/Auto/Setpoint/DriveDistanceMeters` | 自动行驶距离 | 0 ~ 1.8 m | **保留** |
| `/Dashboard/Shooter/Setpoint/EjectRps` | 往回发射转速 | 0 ~ 120 | 回默认值 |
| `/Dashboard/Shooter/Setpoint/IdleRps` | 怠速（预起速 / 打完一发后空转） | 0 ~ 120 | 回默认值 |
| `/Dashboard/Dumper/FeedDuty` | 发射时 feed 出力 | 0 ~ 1 | 回默认值 |
| `/Dashboard/Dumper/IntakeDuty` | 收球时 intake 出力 | 0 ~ 1 | 回默认值 |

> **重启后保留**的四项是 NetworkTables 的 persistent entry，值存在 roboRIO 的
> `/home/lvuser/networktables.json` 里，机器人程序重启后自动恢复，不用重调。其余四项存在
> `Tunables.java` 里，**重启后回到 `Constants.java` 的默认值**，调满意了记得把数字抄回 `Constants`，
> 不然下次开机就没了。自动程序与方向两个下拉框重启后分别回 `None` 和 `Backward`；`T3 Pro Layout` 选择会保留。
>
> 面板上填进去的 NaN / 无穷大会被忽略（沿用上一个值）；飞轮转速会被夹到 0 ~ 120，
> 自动距离会被夹到 0 ~ 1.8，两个 duty 限制在 0 ~ 1；这些被夹过的值都会写回面板，
> 数字框 / 滑条会显示机器人实际采用的值。
>
> 两件事容易踩：持久化的值**优先于代码**，改了 `Constants.kShooterRps` 不会生效，想回到代码里的
> 默认值就把滑条拖回去；值变化后 NetworkTables 大约 1 秒才存盘，改完立刻断电会丢这次改动。

### 建议的版面

仓库布局的 `Main` 页签已经带上全部常用控件（下一节）。其余 key 想摆整齐，建议另加一个
`Tuning` tab，分三块：

- **左**：Shooter RPS / Target / Error 三个 `Large Text Display`，外加 AtSpeed 指示灯
- **中**：三个 Setpoint 滑块
- **右**：FeedDuty / IntakeDuty 滑块 + Auto Slot / Recording

调参时盯着 `ErrorRps`：稳态应该收敛到 ±2 以内，一直在正负之间来回跳说明 kP 大了。

### 布局文件：Main 单页

仓库带了一份布局 `src/main/deploy/elastic-layout-1225.json`：一个 **Main** 页签、十二个 widget，
跟着代码一起部署，换电脑不用重摆。所有控件都限制在 6 格（768）宽，适配窗口。2026-12-25 起按规则
按文件名日期同步规则更新为当日日期 `1225`，并新增第 4 行三个只读标定 / 状态控件。

| widget | 类型 | topic / 作用 |
|---|---|---|
| E-Stop | `Toggle Button` | `/Dashboard/EStop`，取消所有命令并停输出 |
| A-Stop (Auto) | `Toggle Button` | `/Dashboard/Auto/AStop`，只停当前自动 |
| Anti-Jam | `Toggle Switch` | 反卡球开关，默认关 |
| Auto Selector | `ComboBox Chooser` | `/SmartDashboard/Auto Selector`，默认 None；含四套 `Trench-*` 选项 |
| Auto Drive Direction | `ComboBox Chooser` | `/SmartDashboard/Auto Drive Direction`，默认 Backward |
| T3 Pro Layout | `ComboBox Chooser` | `/SmartDashboard/Controller Layout`，XInput / DS4，默认 XInput，持久化 |
| Auto Drive Distance (m) | `Number Slider` | 0 ~ 1.8 m，步进 0.1，松手才发值 |
| Auto Shooter Target Speed (RPS) | `Text Display` | 固定自动专用数字输入，0 ~ 120 rps |
| Shooter Target Speed (RPS) | `Text Display` | 手动专用数字输入，0 ~ 120 rps |
| Left Drive (m) | `Large Text Display` | `/Drive/LeftMeters`，只读左轮里程（标定距离用，纯只读不回写） |
| Right Drive (m) | `Large Text Display` | `/Drive/RightMeters`，只读右轮里程（标定距离用，纯只读不回写） |
| Shooter At Speed | `Boolean Box` | `/Dashboard/Shooter/AtSpeed`，只读飞轮到速灯 |

怎么用：

1. 部署代码（`src/main/deploy/` 下的文件会一起传上去）。
2. Elastic 连上机器人后按 `Ctrl+D`（Load Layout From Robot）→ 选 `elastic-layout-1225` → `Full Reload`。
   没连机器人也可以 `File → Open Layout` 直接打开仓库里这个文件；下拉框要连上机器人后才有选项。
3. 其他 key 照上面的表手动 Add widget，或者往这个文件里继续加。

**软件停止按钮**：E-Stop 取消所有命令，并在每个周期停止底盘和机构输出；复位顺序为
**Disable → 再按一次 E-Stop 清除 → Enable**。A-Stop 取消当前自动并持续停输出，清除按钮不会让
这次自动重新启动；下一次自动开始时读取当前按钮状态。这两个按钮通过程序取消命令并写零输出，
不改变 roboRIO 的硬件使能状态。

手柄 **B / Circle** 与 Elastic 的 **E-Stop** 共用同一个锁存：按下当拍先停底盘、停全部机构并清掉
预起速，同时把软件 E-Stop 置为 true，调度器随后取消默认驾驶、发射、收球、吐球及回放等所有命令；
松手不会自动恢复。复位同样必须 **Disable → 在 Elastic 把 E-Stop 切回 false → Enable**。
这是软件停止，不替代硬件急停按钮、主断路器和物理安全流程。

**手动与自动转速分开**：`Shooter Target Speed` 只改手动 RT 发射及录制时录下的动作；
`Auto Shooter Target Speed` 只改 `Shoot Only`、`Drive + Shoot` 和四套 `Trench-*` 自动。手动与自动这两套转速设置都持久化，重启后保留。
数字输入后点提交；转速为 0 时飞轮停、feed 不转。自动距离与方向同时用于 `Drive + Shoot` 和
`Drive + Intake`，录制回放仍按 CSV 原样执行。

### Widget 类型速查

| 用途 | Elastic 里的类型 | 关键属性 |
|---|---|---|
| 显示数字（转速/误差） | `Text Display` | `topic`, `period` |
| 只读数值 / 大字号显示 | `Large Text Display` | `topic`, `period`（`data_type` 按 topic 填 `double`） |
| 可拖动的参数 | `Number Slider` | `topic`, `min_value`, `max_value`, `divisions`, `update_continuously` |
| 开关 | `Toggle Switch` | `topic` |
| 锁存按钮 | `Toggle Button` | `topic`, `period`, `data_type` |
| 只读条形图 | `Number Bar` | `topic`, `min_value`, `max_value` |
| 是否到速 | `Boolean Box` | `topic`, `true_color`, `false_color` |
| 转速曲线 | `Graph` | `topic`, `time_displayed`, `min_value`, `max_value` |
| 自动选择器 | `ComboBox Chooser` | `topic` = `/SmartDashboard/Auto Selector` |

滑块的 `update_continuously`（旧名 `publish_all`）打开的话拖动过程中持续发值，关掉则松手才发；
仓库自带的自动距离滑条是关的，松手后才改变目标距离。

滑块的 `divisions` 是**刻度个数**，步进 = `(max − min) / (divisions − 1)`，而且每个刻度都会画一个标签：
自动距离 `0 ~ 1.8` 用 19（步进 0.1），duty `0 ~ 1` 用 21（步进 0.05）。两个转速控件使用
`Text Display + show_submit_button`，避免 25 个刻度标签在 6 格宽度下重叠。

**手改布局 json 的话**（按 Elastic 2026.1.1 的源码核对过，`ElasticLayoutTest` 每次构建都会验）：

- 控件的 `x` / `y` / `width` / `height`、滑条的 `min_value` / `max_value` 必须写成**浮点数**（`128.0`）。
  写成整数（`128`）Elastic 会当成没有：位置回退成 0、尺寸回退成一格，控件全叠在左上角。
- `divisions` 相反，要写成整数。
- 每个 widget 的 `topic` 必须是机器人真的会发布的 key，写错了面板上不会有数据。

---

## 9. 已知取舍 / 下一步可以做的

- **没有限位开关**：靠电流限制保护，如果机构有硬限位，建议加 `DigitalInput`。
- **反卡球是被动的**：Elastic 上的 Anti-Jam 只按时序避让（到速前 feed 反转、上过速后掉速停喂），
  要人去开；球已经卡死了还是按 Y。进阶可以用 `getStatorCurrent()` 判断堵转，自动反转 200ms。
- **反卡球的反转出力没上车调过**：`kAntiJamFeedDuty = -0.25` 是较轻的反转量级估值，没有实车依据。
  退不动球（等于没开）或者退得太猛把球退出仓，都要实车调。
- **没有里程计/陀螺仪**：自动走的是"相对距离"，几米内够用；距离长了会累积偏差。
  要做直线纠偏和全向定位，加 Pigeon 2 + `DifferentialDriveOdometry`。
- **没有 SysId 辨识**：kS/kV 是手估的，有机器人后跑一次 SysId 会准很多。
- **自动是"开环拼接"**：距离+角度，没有路径规划。走曲线/连续路径再接 PathPlanner。
- **录制回放也是开环**：见第 7 节，换电池/换场地会漂，这是原理决定的，不是 bug。
- **六轮差速转弯会"搓地"**：中间轮横向摩擦大，原地转向电流高，属正常现象，别把电流限制调太高。

---

## 10. 安全

- 第一次上电前，**把机器人架起来**，手放急停旁边。
- 堵转调参后的电流限制：底盘每侧 **100A 定子 / 55A 供电**（80A/45A 在实车仍然堵转后上调）；
  飞轮 50A/30A、intake 40A/25A。底盘仍保留过流保护，不能继续无上限放大；测试时盯住实时
  `StatorCurrent` / `SupplyCurrent`、电池电压与电机温度，若供电限流长期顶住或电压跌破 10V，
  应检查电池、主回路与机械阻力，而不是继续上调限流。
  **feed 主（Kraken X60）从（Kraken X44）的定子与供电限流均关闭**：加入 50A/25A 限流后实车反馈仍然一直堵转，用户要求恢复
  无限流以取得最大出力。失去过流保护后严禁长时间卡球硬推，必须盯住 feed 电流、温度与电池电压。
- 2026-12-25 实测 teleop 电池电压最低 7.71V、多次跌破 10V：正常 feed 出力从 0.95 降到 0.70、
  eject feed 从 0.70 降到 0.55；怠速从 30 降到 15 rps，避免高于 shooter 目标 27 rps 时提前放行。
  这些仍是上车调试起点：若 0.70 无限流仍送球无力，再以 0.05 为步进回调 `kFeedDuty` 并同时看
  `StatorCurrent` / `SupplyCurrent` 和电池电压，先排查机械阻力而不是继续长时间硬推。
- `DumperSubsystem.stopAll()` 只负责把 Dumper 全部机构停掉；手柄 **B / Circle** 的应急全停绑定在
  `RobotContainer`，会同时停底盘和机构，并锁存到软件 E-Stop。必须按第 8 节的
  **Disable → 在 Elastic 清除 E-Stop → Enable** 才恢复；软件停止不等同于硬件急停。

---

## 11. 许可与致谢

- 本仓库的代码与文档采用 [MIT License](LICENSE)
- 机器人框架基于 [WPILib](https://wpilib.org/)（BSD-3-Clause，见 [WPILib-License.md](WPILib-License.md)）；源自 WPILib 及其模板的文件仍遵循该许可，版权声明予以保留
