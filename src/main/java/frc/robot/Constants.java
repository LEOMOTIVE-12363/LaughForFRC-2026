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
  public static final boolean kInvertTurn = false;

    // ---- 手感 ----
    /** 摇杆死区，防止松手后机器人自己爬。 */
    public static final double kDeadband = 0.06;

    /** 平方输入：低速更细腻，高速依然满输出。 */
    public static final boolean kSquareInputs = true;

    /** 输出上限，调试时可临时降到 0.4 让机器人慢一点。 */
    public static final double kMaxOutput = 1.0;

    // ---- 电流保护 ----
    // 两台 Kraken 同时起步很容易把 120A 主断路器顶掉，先从保守值开始。
    public static final double kStatorCurrentLimit = 70.0;
    public static final double kSupplyCurrentLimit = 45.0;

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
   * Dumper 机构：一颗 intake roller、两颗 feed、一颗主 roller（发射轮）。
   *
   * <p>全部是 Kraken X60 + TalonFX（Phoenix 6）。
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
     * 两颗 feed 电机是否镜像安装（同一根轴上左右对置）。
     *
     * <p>镜像装 -> true（跟随电机反向）；同向同轴 -> false。
     * 判断方法：手动给两颗电机 +0.1 输出，看是否把球往同一个方向送。
     */
    public static final boolean kFeedFollowerOpposed = false;

    public static final boolean kShooterInverted = false;

    // ---- 开环输出（0~1）----
    /** 收球时 intake roller 的出力。 */
    public static final double kIntakeDuty = 0.85;

    /** 收球时 feed 的"辅助吸入"出力。不想让 feed 转就设 0。 */
    public static final double kFeedAssistDuty = 0.25;

    /** 发射时 feed 的出力。 */
    public static final double kFeedDuty = 0.95;

    /** 卡球时所有机构反转的出力（负值）。 */
    public static final double kUnjamDuty = -0.6;

    // ---- 往回发射（eject）----
    // 和正常发射完全同一个出口，只是飞轮换一套更低的目标转速，把球轻轻打到身后。
    // 所以它也是一套完整的速度环 + 到速锁存，逻辑和 RT 的发射一模一样。
    //
    // 这一组参数独立于 kShooterRps，改这里不会影响正常打靶。

    /** eject 时飞轮的目标转速（rps）。自己打靶测，一般比 kShooterRps 低 10~30。 */
    public static final double kEjectRps = 30.0;

    /** eject 时 feed 的出力。低转速下给太猛容易把球压住，可以从 0.8 往下试。 */
    public static final double kEjectFeedDuty = 0.8;

    /** eject 时 intake 的出力。往回发射用不到 intake，保持 0。 */
    public static final double kEjectIntakeDuty = 0.0;

    // ---- 主 roller 速度环 ----
    /**
     * 目标转速，单位：转/秒（rps），指机构侧（考虑 gear ratio 之后）的转速。
     *
     * <p>1 rps = 60 rpm。上层四颗已经换成 <b>Kraken X44</b>，空载 7758 rpm ≈ 129 rps，
     * 所以 65 rps 约占空载的 50%，余量充足；具体值仍要场上打靶确定。
     */
    public static final double kShooterRps = 65.0;

    /** 固定发射自动的独立目标转速（rps），与手动发射设置分开。 */
    public static final double kAutoShooterRps = 65.0;

    /**
     * 怠速：预起速、以及打完一发之后的空转转速（rps）。
     *
     * <p>比正常发射低，省电、安静，也不会让球在仓里被气流推走。
     * 如果想让 X 键直接把飞轮拉到"可发射"状态，就把它填成和 {@code kShooterRps} 一样。
     */
    public static final double kPreSpinRps = 30.0;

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
     * <p><b>没有实车依据</b>：先取和 {@code kFeedAssistDuty} 同一个量级，往轻里取——退不动球
     * 只是等于没开，退得太猛会把球整个退出仓。上车试了再调。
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
    // 上层四颗是 Kraken X44，不是 X60：
    //   堵转 279 A / 堵转扭矩 4.11 N·m / 峰值功率 823 W
    // 同样的电流数字对 X44 来说比 X60 更"狠"，所以整体降一档，避免过热和掉压。
    // 如果实测不烫、不 brownout，可以每次加 5 A 往上试。
    public static final double kShooterStatorLimit = 50.0;
    public static final double kShooterSupplyLimit = 30.0;

    public static final double kIntakeStatorLimit = 40.0;
    public static final double kIntakeSupplyLimit = 25.0;
  }
}
