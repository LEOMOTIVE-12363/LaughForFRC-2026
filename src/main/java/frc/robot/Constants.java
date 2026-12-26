package frc.robot;

/**
 * 所有"魔法数字"集中在这里。
 *
 * <p>改硬件只改这个文件，不要散落在各个子系统和命令里。
 */
public final class Constants {
  private Constants() {}

  /** 底盘：六轮差速，左右各一颗 Kraken X60（经链条/皮带带三颗轮）。 */
  public static final class Drive {
    private Drive() {}

    // ---- CAN ID ----
    public static final int kLeftMotorId = 1;
    public static final int kRightMotorId = 2;

    // ---- 方向 ----
    /** 如果推摇杆向前机器人却后退，把这个反过来。 */
    public static final boolean kLeftInverted = false;

    public static final boolean kRightInverted = true;

  /**
   * 如果推摇杆向右、车却往左转，把这个改成 true。
   *
   * <p>手动驾驶和自动的 {@code turnInPlace} 都会跟着镜像，两边方向始终一致。
   * 差速底盘直行正常时转向不会单独反；真反了一般是 {@code kLeftInverted} /
   * {@code kRightInverted} 配错，先查那两个。
   */
  public static final boolean kInvertTurn = true;

    // ---- 手感 ----
    /** 摇杆死区，防止松手后机器人自己爬。 */
    public static final double kDeadband = 0.06;

    /** 平方输入：低速更细腻，高速依然满输出。 */
    public static final boolean kSquareInputs = true;

    /** 输出上限，调试时可临时降到 0.4 让机器人慢一点。 */
    public static final double kMaxOutput = 1.0;

    // ---- 电流保护 ----
    // 两台 Kraken 同时起步/六轮搓地转向很容易把 120A 主断路器顶掉。
    // 实车反馈 80A 定子 / 45A 供电仍堵转：低速重载时 45A 供电限流先卡住扭矩。
    // 提高到 100A 定子 / 55A 供电/侧（仍保留保护）：重点观察电压是否再跌破 10V、电机温度与断路器。
    public static final double kStatorCurrentLimit = 100.0;
    public static final double kSupplyCurrentLimit = 55.0;

    // ------------------------------------------------------------------
    // 自动：距离换算（这两个数必须标定，否则自动会走到错误的位置）
    // ------------------------------------------------------------------

    /**
     * 传动比：电机转 N 圈、轮子转 1 圈就填 N。直连填 1。
     *
     * <p><b>别留 1.0</b>——六轮底盘的减速箱通常是 6~10:1，留 1 会让自动只走实际距离的
     * 1/N。数一下减速箱齿数，或者查你们用的 gearbox 规格。
     */
    public static final double kDriveGearRatio = 1.0;

    /** 轮子直径（米）。6 寸轮 = 0.1524。 */
    public static final double kWheelDiameterMeters = 0.1524;

    public static final double kWheelCircumferenceMeters = Math.PI * kWheelDiameterMeters;

    /** 左右轮中心距（米），原地转向要用；量实际接触点之间的距离。 */
    public static final double kTrackWidthMeters = 0.60;

    // ------------------------------------------------------------------
    // 自动：位置环增益（输出是占空比 -1~1，误差单位是米）
    // ------------------------------------------------------------------

    public static final double kAutoKp = 1.5;
    public static final double kAutoKi = 0.5;
    public static final double kAutoKd = 0.0;

    /** 到点判定容差（米）。 */
    public static final double kAutoToleranceMeters = 0.02;

    /** 判定到点时允许的残余速度（m/s），防止"冲过目标再回来"来回蹭。 */
    public static final double kAutoSettleVelocity = 0.15;

    /** 自动时最大输出，先留一点余量，别一上来就满输出打滑。 */
    public static final double kAutoMaxOutput = 0.8;

    /**
     * 自动里走一段距离、或原地转一次角度的最长时间（秒）。
     *
     * <p>到不了设定点（被挡住、打滑）就停下，接着跑后面的动作，不让整段自动挂死。
     * 正常情况下走不到这个时间；实车上如果够不着设定点的动作太多，再按实际调整。
     */
    public static final double kAutoMoveTimeoutSec = 8.0;

    /** 自动行驶的默认距离（米），沿用原 Drive + Shoot 的距离。 */
    public static final double kAutoDriveDefaultDistanceMeters = 1.8;

    /**
     * 贴着 Hub 背面、沿无 Tower 路线直线倒退的几何上限（米）。
     *
     * <p>Hub 背面距 Alliance Wall = 158.6 - 47/2 = 135.1 in。按 110 in 最大 ROBOT
     * PERIMETER 和两侧各 4 in 的保险杠外伸，最大车长按 63 in 计；车轮位移上界为
     * (135.1 - 63) * 0.0254 = 1.83134 m，面板向下取 1.8 m。
     */
    public static final double kAutoDriveMaxDistanceMeters = 1.8;
  }

  /**
   * Trench 自动（Trench 出去吸球、同侧 Bump 或 Trench 回来、过起始线后朝 Hub 发射）的路线参数。
   *
   * <p>发车约定：机器人在 Alliance Zone 内、前（intake 侧）保险杠在 Robot Starting Line 后缘，
   * intake 朝 neutral zone（不朝 Hub），整车贴所选左 / 右外侧 Trench 口停放（贴场地最外边缘、靠护栏
   * 一侧），<b>不是</b>停在 Trench 与 Hub 之间的 Bump 位置。左 / 右以面对 neutral zone 时的车体左右
   * 为准，全部动作都是相对距离与相对转角，红蓝通用。
   *
   * <p>机构方向契约：intake 在车头（{@code driveDistance} 正值的前进端），shooter 在车尾（相差
   * 180°），固定 hood 没有角度调节，所以靠最后原地转向把车尾 shooter 对准 Hub。
   *
   * <p>下面这些路线距离 / 角度 / 超时大多是待实车标定的初始值，{@code kRobotHalfLengthMeters}
   * 还是半车长假设值。{@link Drive#kDriveGearRatio} 为 1.0 占位时距离 / 角度都走不准。
   */
  public static final class AutoTrench {
    private AutoTrench() {}

    // ---- 官方场地几何（AndyMark）----
    // 来源：2026 Game Manual §5.3~5.6 与 WPILib 2026-rebuilt-andymark.json AprilTag 布局

    /** 场地宽（米）：AndyMark 8.043（Welded 为 8.069，相差约 2.6 cm）。 */
    public static final double kFieldWidthMeters = 8.043;

    /** Robot Starting Line 距本 Alliance Wall 的距离（米）：Alliance Zone 深 158.6 in。 */
    public static final double kStartingLineXMeters = 158.6 * 0.0254;

    /** 起始线前 Trench / Hub 障碍带深度（米）：47 in，远边约在 5.22 m 处。 */
    public static final double kStripDepthMeters = 47.0 * 0.0254;

    /**
     * Trench 净宽开口中心距同侧护栏（米）：Trench AprilTag Y = 0.6312。
     *
     * <p>净宽开口宽 50.34 in（约 1.279 m），中心对准这个开口。
     */
    public static final double kTrenchCenterFromGuardrailMeters = 0.6312;

    /**
     * 同侧 Bump 坡道中心距同侧护栏（米），默认 2.25。
     *
     * <p>官方场地渲染图量得坡道面约 1.28~3.21 m，中心约 2.25 m；可实车卷尺复核。
     */
    public static final double kBumpCenterFromGuardrailMeters = 2.25;

    /** Hub 顶部开口水平参考点 X（米）：Hub 前后两面 AprilTag X 的中点 (4.0079 + 5.2152) / 2。 */
    public static final double kHubTargetXMeters = (4.0079 + 5.2152) / 2.0;

    // ---- 车体与发车位置（待实测 / 调整）----

    /**
     * 半车长（米）：沿 intake→shooter 轴的保险杠半长。
     *
     * <p>实车车长未提供，先按约 1.1 m 车长占位，量完保险杠总长后改成实测一半。
     */
    public static final double kRobotHalfLengthMeters = 0.55;

    /** 发车时前保险杠在起始线后方留的距离（米），默认 5 cm；贴线发车改成 0。 */
    public static final double kStartBumperBehindLineMeters = 0.05;

    // ---- 路线几何（初始标定值，实车调）----

    /**
     * 穿出 Trench 后车尾保险杠越过障碍带远边的余量（米）。
     *
     * <p>保证整车出 Trench 后再转向，不在 Trench 里原地打转扫立柱。
     */
    public static final double kExitMarginMeters = 0.30;

    /**
     * 出 Trench 后先朝场心小转的角度（度）：随后开 intake 走一小段再补转剩下的角到 90°。
     *
     * <p>不直接原地转 90° 的原因：Trench 中心距护栏只有 0.631 m，原地大角度转向车尾角会扫到护栏。
     */
    public static final double kIntakeNudgeTurnDeg = 15.0;

    /**
     * 小角度转完之后边开 intake 边往场心走的距离（米）。
     *
     * <p>走完再补转剩下的 {@code 90 - kIntakeNudgeTurnDeg} 度，凑成朝场心的 90°。
     */
    public static final double kIntakeNudgeMeters = 0.60;

    /**
     * Bump 返回时从 Trench 中心线往场心的总吸球横移量（米，含上面 nudge 已横移的分量）。
     *
     * <p>默认 = Bump 与 Trench 中心距护栏的差（2.25 − 0.6312 ≈ 1.62 m），落到 Bump 中心线上；
     * 改这个值后最后对 Hub 的瞄准角会自动重算，但回场位置可能偏离 Bump 坡道中心。
     */
    public static final double kIntakeDistanceBumpReturnMeters =
        kBumpCenterFromGuardrailMeters - kTrenchCenterFromGuardrailMeters;

    /** Trench 返回时从 Trench 中心线往场心吸球的总横移量（米），随后掉头退回 Trench 走廊。 */
    public static final double kIntakeDistanceTrenchReturnMeters = 0.90;

    /**
     * Trench 返回时直穿 Trench 的车中心相对 Trench 中心线往场心方向的偏移（米）。
     *
     * <p>保留一点内偏（默认 0.14 m）让车中心离护栏更远，对准 −X 和最后瞄准转向时不扫护栏；
     * 同时整车仍在 Trench 净宽 1.279 m 开口内（对约 0.86 m 宽车体仍有数厘米净宽余量）。
     */
    public static final double kTrenchReturnLaneOffsetMeters = 0.14;

    /** 回来时车尾（shooter 侧）保险杠越过起始线进入联盟区的距离（米），保证整车过线后才发射。 */
    public static final double kShootLineClearanceMeters = 0.30;

    // ---- 时序预算（初始值，待实车确认）----

    /**
     * 发射前行驶 / 吸球 / 对齐阶段的总超时（秒）：超时后跳到瞄准与发射，不让整段卡在 15 秒外。
     *
     * <p>预算关系：kDrivePhaseTimeoutSec（10）+ kAimTurnTimeoutSec（2）+ 发射窗口（2 秒）
     * = 14.0 s &lt; 15 s 自动阶段，留 1 s 余量。瞄准转向单独计时，不被前面行驶超时吃掉。
     */
    public static final double kDrivePhaseTimeoutSec = 10.0;

    /** 最后对准 Hub 的原地瞄准转向超时（秒），单独计时。 */
    public static final double kAimTurnTimeoutSec = 2.0;
  }

  /**
   * Dumper 机构：intake（X44）、feed 主电机（X60）+ feed 从电机（X44）、shooter（X44），
   * 均为 TalonFX。
   *
   * <p>2026-12-26 用户确认 feed 改为 Kraken X60 作 leader、Kraken X44 作 follower。因此全车为：
   * 底盘左右各一颗 X60（CAN 1、2），Dumper 的 feed leader 也是 X60（CAN 4）；intake（CAN 3）、
   * feed follower（CAN 5）和 shooter（CAN 6）是 X44。模型变化只涉及 feed 主电机，所有 ID 不变。
   */
  public static final class Dumper {
    private Dumper() {}

    // ---- CAN ID ----
    public static final int kIntakeId = 3;
    public static final int kFeedLeaderId = 4;
    public static final int kFeedFollowerId = 5;
    public static final int kShooterId = 6;

    // ---- 方向 ----
    public static final boolean kIntakeInverted = false;
    public static final boolean kFeedLeaderInverted = false;

    /**
     * feed 的 X44 从电机是否相对 X60 主电机镜像安装（同一根轴上左右对置）。
     *
     * <p>镜像装 -> true（跟随电机反向）；同向同轴 -> false。
     * 判断方法：给 X60 leader 正输出，看 X44 follower 是否把球往同一个方向送。
     */
    public static final boolean kFeedFollowerOpposed = false;

    public static final boolean kShooterInverted = true;

    // ---- 开环输出（0~1）----
    /** 收球时 intake roller 的出力。 */
    public static final double kIntakeDuty = 0.6;

    /**
     * 正常发射时 feed 的出力。
     *
     * <p>实车出现 feed 堵转：从 0.95 下调到 0.70，减小把球硬压向飞轮/出口的力量。
     * 若出现送球无力导致飞轮空转，再以 0.05 为步进回调并盯住 feed 定子电流与温度。
     */
    public static final double kFeedDuty = 0.70;

    /** 吐球时 intake 与 feed 一起反转的出力（负值）；飞轮不参与反转。 */
    public static final double kUnjamDuty = -0.6;

    // ---- 往回发射（eject）----
    // 和正常发射完全同一个出口，只是飞轮换一套更低的目标转速，把球轻轻打到身后。
    // 所以它也是一套完整的速度环 + 到速锁存，逻辑和 RT 的发射一模一样。
    //
    // 这一组参数独立于 kShooterRps，改这里不会影响正常打靶。

    /** eject 时飞轮的目标转速（rps）。自己打靶测，一般比 kShooterRps 低 10~30。 */
    public static final double kEjectRps = 20.0;

    /** eject 时 feed 的出力。同样从 0.70 下调到 0.55，避免低转速下把球压住导致堵转。 */
    public static final double kEjectFeedDuty = 0.55;

    /** eject 时 intake 的出力。往回发射用不到 intake，保持 0。 */
    public static final double kEjectIntakeDuty = 0.0;

    // ---- 主 roller 速度环 ----
    /**
     * 目标转速，单位：转/秒（rps），指机构侧（考虑 gear ratio 之后）的转速。
     *
     * <p>1 rps = 60 rpm。shooter 是 <b>Kraken X44</b>，空载 7758 rpm ≈ 129 rps；
     * 具体目标仍要场上打靶确定。
     */
    public static final double kShooterRps = 27.0;

    /** 固定发射自动的独立目标转速（rps），与手动发射设置分开。 */
    public static final double kAutoShooterRps = 30.0;

    /**
     * 怠速：预起速、以及打完一发之后的空转转速（rps）。
     *
     * <p>必须明显低于正常发射和往回发射的目标（至少多出一个到速容差），否则开着预起速按发射键，
     * 会一上来就被判定为"已到速"并立刻喂球，把球压死在低速飞轮上。本值 15 rps：
     * 手动目标 27 rps 要上升 12 rps 才到速，往回发射目标 20 rps 也要上升 5 rps。
     */
    public static final double kPreSpinRps = 15.0;

    /** 认定"到速"的容差（rps）。 */
    public static final double kShooterToleranceRps = 3.0;

    // ---- Elastic 面板：飞轮目标转速与反卡球 ----
    /**
     * 飞轮目标转速的上下限（rps）：从面板抄回来时的夹取范围。
     *
     * <p>滑出界或从别处填进来的越界值会被夹回这个范围。上限 120 低于 Kraken X44 的空载转速
     * （约 129 rps），给电池压降留一点余量。
     */
    public static final double kShooterMinRps = 0.0;

    public static final double kShooterMaxRps = 120.0;

    /** 反卡球开关的默认值：关。打开后的发射时序见 {@code DumperSubsystem#runShotCycle}。 */
    public static final boolean kAntiJamDefault = false;

    /**
     * 反卡球打开、飞轮还没到速时 feed 的出力（负值 = 反转，把球退离正在加速的飞轮）。
     *
     * <p><b>没有实车依据</b>：先取一个较轻的反转量级——退不动球只是等于没开，退得太猛会把球
     * 整个退出仓。上车试了再调。
     */
    public static final double kAntiJamFeedDuty = -0.25;

    /**
     * 回放整段录像时，等飞轮到速的最长时间（秒）。每次目标转速往上跳（比如 怠速 -> 发射）
     * 都重新计时。
     *
     * <p>到速就立刻送球；超过这个时间即使还没到速也送，避免整段卡死。
     * 等速的时候机构的时间轴原地等，到速之后这一发完整放出来，所以调大它只是多等一会儿，
     * 不会把送球截短。电量弱、飞轮起转慢的时候把它调大（比如 2.5），可以少打软球。
     */
    public static final double kRecordedSpinUpTimeoutSec = 2.0;

  /**
   * 机构总减速比：电机转 N 圈，roller 转 1 圈就填 N。直连填 1。
   *
   * <p>它只用来换算速度反馈（{@code SensorToMechanismRatio}），所以留 1.0 也能正常工作：
   * 这时 {@code kShooterRps}、{@code kPreSpinRps}、{@code kEjectRps} 和 {@code kShooterKv}
   * 都是电机侧的数值，前后一致。真填了 N 的话，转速要改成机构侧的（原来的 1/N），
   * {@code kShooterKv} 和 {@code kShooterKp} 都要乘 N，目标转速得重新打靶。
   */
  public static final double kShooterGearRatio = 1.0;

    // ---- 速度环增益（Slot0）----
    // 单位约定（Phoenix 6）：kS = 伏特，kV = 伏特/(转/秒)，kP = 伏特/(转/秒) 的误差。
    //
    // kV 的估算：12V / 空载最高转速(rps)。
    //   Kraken X60：6000 rpm = 100 rps -> kV ≈ 0.12
    //   Kraken X44：7758 rpm = 129.3 rps -> kV ≈ 0.093   ← 现在是这个
    // 如果 roller 有 2:1 减速，机构侧最高转速只有 64.6 rps，kV 就要填 12/64.6 = 0.186。
    // 换了电机之后 kS 也要重测：从 0 慢慢加电压，找到刚好起转的值。
    public static final double kShooterKs = 0.15;
    public static final double kShooterKv = 0.093;
    public static final double kShooterKp = 0.35;
    public static final double kShooterKi = 0.0;
    public static final double kShooterKd = 0.0;

    // ---- 电流保护 ----
    // intake、feed follower、shooter 是 Kraken X44；feed leader 是 Kraken X60，
    // 但两颗 feed 的限流均关闭：
    //   堵转 279 A / 堵转扭矩 4.11 N·m / 峰值功率 823 W
    // 同样的电流数字对 X44 来说比 X60 更"狠"，所以 intake / shooter 保持较低的保护值，
    // 避免过热和掉压。
    // 如果实测不烫、不 brownout，可以每次加 5 A 往上试。
    public static final double kShooterStatorLimit = 50.0;
    public static final double kShooterSupplyLimit = 30.0;

    public static final double kIntakeStatorLimit = 40.0;
    public static final double kIntakeSupplyLimit = 25.0;
  }
}
