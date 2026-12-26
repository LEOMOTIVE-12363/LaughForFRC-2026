package frc.robot.subsystems;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Tunables;
import java.util.function.DoubleSupplier;

/**
 * Dumper：intake X44（收球）+ feed 主电机 X60 / 从电机 X44（送球）+ shooter X44（发射轮）。
 *
 * <p>策略：
 *
 * <ul>
 *   <li>收球：只转 intake，feed 保持停止
 *   <li>发射：主 roller 先闭环加速到目标转速，<b>到速之后</b>才让 feed 送球
 *   <li>往回发射：同一个出口，换成 {@code kEjectRps} 的低转速，同样等到速才送球
 *   <li>反卡球：Elastic 上的开关，打开后到速前 feed 反转、掉速时停喂（见 {@link FeedGate}）
 *   <li>吐球：按住时只把 intake 和 feed 一起反转，飞轮与预起速不受影响
 * </ul>
 *
 * <p>主 roller 用 TalonFX 板载速度环（{@link VelocityVoltage}），而不是在 roboRIO 上
 * 跑 PID：CAN 延迟小、20ms 周期不会拖累控制精度，代码也更短。
 */
public class DumperSubsystem extends SubsystemBase {

  private final TalonFX m_intake = new TalonFX(Constants.Dumper.kIntakeId);
  /** feed 主电机：Kraken X60（CAN 4），直接接收 DutyCycleOut。 */
  private final TalonFX m_feedLeader = new TalonFX(Constants.Dumper.kFeedLeaderId);

  /** feed 从电机：Kraken X44（CAN 5），只通过 Follower 请求跟随 X60 主电机的输出。 */
  private final TalonFX m_feedFollower = new TalonFX(Constants.Dumper.kFeedFollowerId);
  private final TalonFX m_shooter = new TalonFX(Constants.Dumper.kShooterId);

  private final DutyCycleOut m_intakeOut = new DutyCycleOut(0.0);
  private final DutyCycleOut m_feedOut = new DutyCycleOut(0.0);
  private final DutyCycleOut m_shooterOut = new DutyCycleOut(0.0);
  private final VelocityVoltage m_shooterVelocity = new VelocityVoltage(0.0);

  /**
   * feed 跟随电机的请求。
   *
   * <p>由 X44 follower 跟随 X60 leader。存下来是为了每个周期重发：
   * follower 单独掉电重启后会丢失控制请求，
   * 不重发的话它就一直不转，直到重启机器人程序。
   */
  private final Follower m_feedFollowerRequest =
      new Follower(
          Constants.Dumper.kFeedLeaderId,
          Constants.Dumper.kFeedFollowerOpposed
              ? MotorAlignmentValue.Opposed
              : MotorAlignmentValue.Aligned);

  /** 当前目标转速，0 表示没在要求加速。 */
  private double m_targetRps = 0.0;

  /**
   * 发射"已上速"锁存 + 反卡球，见 {@link FeedGate}。
   *
   * <p>球撞上发射轮会瞬间掉速，如果按"实时到速"来判断，feed 会一顿一顿地送球，
   * 所以一旦上过速就保持送球，直到松开按键（反卡球关着时）。
   */
  private final FeedGate m_feedGate = new FeedGate();

  /** 最近一次下发的机构输出，录制自动路径时需要读取。 */
  private double m_lastIntakeDuty = 0.0;

  private double m_lastFeedDuty = 0.0;

  /** 预起速开关：X 键切换，开启后飞轮保持空转，随时可以喂球。 */
  private boolean m_preSpin = false;

  /**
   * 是否正有发射 / 往回发射命令接管飞轮。
   *
   * <p>与 {@link #m_feedGate} 的"到速锁存"不同：起转阶段还没有锁存，但飞轮已经归发射命令管。
   * X 在这时只记录预起速意愿，不把正在起转 / 喷球的飞轮掐掉；B 的应急全停会直接取消发射命令。
   */
  private boolean m_shotActive = false;

  // 遥测：在 Elastic / AdvantageScope 里直接看数据，比猜快得多
  private final DoublePublisher m_rpsPub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Dumper/ShooterRps").publish();
  private final DoublePublisher m_targetPub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Dumper/ShooterTargetRps").publish();
  private final BooleanPublisher m_atSpeedPub =
      NetworkTableInstance.getDefault().getBooleanTopic("/Dumper/ShooterAtSpeed").publish();
  private final BooleanPublisher m_preSpinPub =
      NetworkTableInstance.getDefault().getBooleanTopic("/Dumper/PreSpin").publish();

  // 电机故障诊断：请求 duty / 电压 / 电流 / CAN 连接（判别表见 README 第 8 节）
  private final DoublePublisher m_feedDutyPub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Dumper/FeedDuty").publish();
  private final DoublePublisher m_feedLeaderVoltagePub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Dumper/FeedLeaderVoltage").publish();
  private final DoublePublisher m_feedFollowerVoltagePub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Dumper/FeedFollowerVoltage").publish();
  private final DoublePublisher m_feedLeaderSupplyPub =
      NetworkTableInstance.getDefault()
          .getDoubleTopic("/Dumper/FeedLeaderSupplyCurrent")
          .publish();
  private final DoublePublisher m_feedFollowerSupplyPub =
      NetworkTableInstance.getDefault()
          .getDoubleTopic("/Dumper/FeedFollowerSupplyCurrent")
          .publish();
  private final DoublePublisher m_feedLeaderStatorPub =
      NetworkTableInstance.getDefault()
          .getDoubleTopic("/Dumper/FeedLeaderStatorCurrent")
          .publish();
  private final DoublePublisher m_feedFollowerStatorPub =
      NetworkTableInstance.getDefault()
          .getDoubleTopic("/Dumper/FeedFollowerStatorCurrent")
          .publish();
  private final BooleanPublisher m_feedLeaderConnectedPub =
      NetworkTableInstance.getDefault().getBooleanTopic("/Dumper/FeedLeaderConnected").publish();
  private final BooleanPublisher m_feedFollowerConnectedPub =
      NetworkTableInstance.getDefault().getBooleanTopic("/Dumper/FeedFollowerConnected").publish();
  private final DoublePublisher m_shooterVoltagePub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Dumper/ShooterVoltage").publish();
  private final DoublePublisher m_shooterSupplyPub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Dumper/ShooterSupplyCurrent").publish();
  private final DoublePublisher m_shooterStatorPub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Dumper/ShooterStatorCurrent").publish();
  private final BooleanPublisher m_shooterConnectedPub =
      NetworkTableInstance.getDefault().getBooleanTopic("/Dumper/ShooterConnected").publish();

  public DumperSubsystem() {
    configureIntake();
    configureFeed();
    configureShooter();

    stopAll();
  }

  // ------------------------------------------------------------------
  // 配置
  // ------------------------------------------------------------------

  private TalonFXConfiguration baseConfig(boolean inverted, NeutralModeValue neutralMode) {
    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = neutralMode;
    config.MotorOutput.Inverted =
        inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.CurrentLimits.StatorCurrentLimit = Constants.Dumper.kIntakeStatorLimit;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = Constants.Dumper.kIntakeSupplyLimit;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    return config;
  }

  private void configureIntake() {
    checkConfig(
        "DumperSubsystem intake 电机 (CAN " + Constants.Dumper.kIntakeId + ")",
        m_intake
            .getConfigurator()
            .apply(baseConfig(Constants.Dumper.kIntakeInverted, NeutralModeValue.Brake)));
    // 仪表盘要显示实时转速，默认 4 Hz 太卡
    m_intake.getVelocity().setUpdateFrequency(20);
  }

  private void configureFeed() {
    // 实车带 50A/25A 限流时 feed 一直堵转无法送球：按用户要求关闭主从 feed 的定子/供电限流，
    // 保留最大出力。失去电流保护后必须盯住电流、温度和电池电压，不能让球卡住硬推。
    var config = feedConfig(Constants.Dumper.kFeedLeaderInverted);
    checkConfig(
        "DumperSubsystem feed 主电机 (CAN " + Constants.Dumper.kFeedLeaderId + ")",
        m_feedLeader.getConfigurator().apply(config));

    // X44 follower 的方向完全由 MotorAlignmentValue 决定，所以这里故意保持 inverted = false，
    // 避免"反转 + Opposed"叠成两倍反转。不能复用 leader 的配置对象：kFeedLeaderInverted
    // 一改成 true，follower 就会被错误地一起反转。
    var followerConfig = feedConfig(false);
    checkConfig(
        "DumperSubsystem feed 从电机 (CAN " + Constants.Dumper.kFeedFollowerId + ")",
        m_feedFollower.getConfigurator().apply(followerConfig));

    m_feedLeader.getVelocity().setUpdateFrequency(20);

    // 电流信号默认 4Hz，诊断太迟钝，提到 20Hz（电压默认 100Hz，不用动）
    m_feedLeader.getSupplyCurrent().setUpdateFrequency(20);
    m_feedLeader.getStatorCurrent().setUpdateFrequency(20);
    m_feedFollower.getSupplyCurrent().setUpdateFrequency(20);
    m_feedFollower.getStatorCurrent().setUpdateFrequency(20);
  }

  /**
   * feed 使用不限制定子/供电电流的配置；X60 leader 方向由参数决定，X44 follower 仍只由
   * Follower 对齐决定。
   */
  private TalonFXConfiguration feedConfig(boolean inverted) {
    var config = baseConfig(inverted, NeutralModeValue.Brake);
    return disableFeedCurrentLimits(config);
  }

  /** 关闭 baseConfig 默认启用的 intake 限流；主从 feed 共用，抽成纯函数方便单测锁住。 */
  static TalonFXConfiguration disableFeedCurrentLimits(TalonFXConfiguration config) {
    config.CurrentLimits.StatorCurrentLimitEnable = false;
    config.CurrentLimits.SupplyCurrentLimitEnable = false;
    return config;
  }

  private void configureShooter() {
    var config = new TalonFXConfiguration();

    // Coast：松手后让飞轮自然滑停。用 Brake 会把能量全灌回电机，又吵又容易报警。
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.MotorOutput.Inverted =
        Constants.Dumper.kShooterInverted
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;

    // 把"电机转数"换算成"机构转数"：填了之后 setpoint 就是 roller 的 rps
    config.Feedback.SensorToMechanismRatio = Constants.Dumper.kShooterGearRatio;

    config.Slot0.kS = Constants.Dumper.kShooterKs;
    config.Slot0.kV = Constants.Dumper.kShooterKv;
    config.Slot0.kP = Constants.Dumper.kShooterKp;
    config.Slot0.kI = Constants.Dumper.kShooterKi;
    config.Slot0.kD = Constants.Dumper.kShooterKd;

    config.CurrentLimits.StatorCurrentLimit = Constants.Dumper.kShooterStatorLimit;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = Constants.Dumper.kShooterSupplyLimit;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;

    checkConfig(
        "DumperSubsystem 发射轮电机 (CAN " + Constants.Dumper.kShooterId + ")",
        m_shooter.getConfigurator().apply(config));

    // 速度信号默认 4Hz，判断"到速"太迟钝，提到 50Hz（只是 CAN 负担，可控）
    m_shooter.getVelocity().setUpdateFrequency(50);

    // 电流信号默认 4Hz，诊断太迟钝，提到 20Hz（电压默认 100Hz，不用动）
    m_shooter.getSupplyCurrent().setUpdateFrequency(20);
    m_shooter.getStatorCurrent().setUpdateFrequency(20);
  }

  /** 配置下发失败时在 Driver Station 明确报出电机名称和状态码，不吞错。 */
  private static void checkConfig(String motorName, StatusCode status) {
    if (!status.isOK()) {
      DriverStation.reportError(motorName + " 配置下发失败: " + status.getName(), false);
    }
  }

  // ------------------------------------------------------------------
  // 收球
  // ------------------------------------------------------------------

  /** 所有机构输出都走这两个方法，顺便记住最后值，供录制使用。 */
  private void setIntake(double duty) {
    m_lastIntakeDuty = duty;
    m_intake.setControl(m_intakeOut.withOutput(duty));
  }

  private void setFeed(double duty) {
    m_lastFeedDuty = duty;
    m_feedLeader.setControl(m_feedOut.withOutput(duty));
  }

  public double getIntakeDuty() {
    return m_lastIntakeDuty;
  }

  public double getFeedDuty() {
    return m_lastFeedDuty;
  }

  public double getShooterTargetRps() {
    return m_targetRps;
  }

  public void startIntake() {
    setIntake(Tunables.intakeDuty);
    // 收球只转 intake；feed 只在发射到速或吐球反转时工作。
    setFeed(0.0);
  }

  public void stopIntake() {
    setIntake(0.0);
    setFeed(0.0);
  }

  // ------------------------------------------------------------------
  // 发射
  // ------------------------------------------------------------------

  /** 只加速，不送球。用于赛前预转、或听到球在仓里想先"上膛"。 */
  public void beginSpinUp() {
    commandShooter(Tunables.preSpinRps);
  }

  /**
   * 把非有限值、0 和负目标一律当作真正停机；正目标才交给板载速度环。
   *
   * <p>目标为 0 时不能下发 {@code VelocityVoltage(0)}：那仍是一条"把转速拉到 0"的闭环请求，
   * 在 Coast 模式下也会对还在旋转的飞轮施加制动电压。停机统一用 0 占空比。
   */
  private void commandShooter(double targetRps) {
    m_targetRps = sanitizeShooterTargetRps(targetRps);
    if (m_targetRps > 0.0) {
      m_shooter.setControl(m_shooterVelocity.withVelocity(m_targetRps));
    } else {
      m_shooter.setControl(m_shooterOut.withOutput(0.0));
    }
  }

  /** 纯函数：只允许有限的非负目标，其它值都视为停转。抽出来供单测。 */
  static double sanitizeShooterTargetRps(double targetRps) {
    return Double.isFinite(targetRps) && targetRps > 0.0 ? targetRps : 0.0;
  }

  /**
   * 正常发射和往回发射共用的"上速 -> 锁存 -> 送球"循环。
   *
   * <p>两者的区别只有目标转速和 feed 出力，控制逻辑完全一致；反卡球开关对两者同样生效。
   *
   * <p><b>反卡球关着时锁存是单向的，这是有意的</b>：只在"第一次到速"时置位，
   * 之后无论球撞上来把转速压掉多少，feed 都持续送球、绝不因为掉速而中断。
   * 掉速后的出球一致性靠调 feed 出力解决，而不是靠"掉速就停喂"——后者会让球一顿一顿地出去。
   * 这段逻辑在 {@link FeedGate} 里，不要把它改成实时判断。
   *
   * <p>反卡球打开时（Elastic 上的 Anti-Jam）：还没到速 feed 先反转，把球退离正在加速的飞轮；
   * 上过速之后再掉速就停喂，等飞轮回到速再接着送。
   */
  private void runShotCycle(double targetRps, double feedDuty) {
    commandShooter(targetRps);

    setFeed(
        m_feedGate.update(
            m_targetRps,
            isShooterAtSpeed(),
            Tunables.antiJam,
            feedDuty,
            Constants.Dumper.kAntiJamFeedDuty));
  }

  public double getShooterRps() {
    return m_shooter.getVelocity().getValueAsDouble();
  }

  public double getIntakeRps() {
    return m_intake.getVelocity().getValueAsDouble();
  }

  public double getFeedRps() {
    return m_feedLeader.getVelocity().getValueAsDouble();
  }

  public boolean isShooterAtSpeed() {
    // 0 表示"没有要求转速"，此时永远不算到速；反向目标不是有效发射目标。
    return m_targetRps > 0
        && Math.abs(getShooterRps() - m_targetRps) <= Constants.Dumper.kShooterToleranceRps;
  }

  private void stopShooterOnly() {
    commandShooter(0.0);
  }

  // ------------------------------------------------------------------
  // 回放录制（整段自动）
  // ------------------------------------------------------------------

  /**
   * 按录像里的机构状态驱动，自己不做判断。
   *
   * <p>"等飞轮到速再送球"的门在 {@link frc.robot.auto.RecordedReplayPlayer} 里，
   * 由它决定每一拍放录像里的哪一帧；这里只负责把结果下发给电机。
   */
  public void applyRecorded(double intakeDuty, double feedDuty, double shooterRps) {
    setIntake(intakeDuty);
    commandShooter(shooterRps);
    setFeed(feedDuty);
  }

  // ------------------------------------------------------------------
  // 预起速（X 键切换）
  // ------------------------------------------------------------------

  public void setPreSpin(boolean on) {
    m_preSpin = on;
    // 发射 / 往回发射还在接管飞轮时只记下意愿，等它的 finallyDo 再切回怠速或停机。
    // 只看到速锁存不够：起转还没到速时锁存仍是 false，会误把正在加速的飞轮掐掉。
    if (m_shotActive) {
      return;
    }
    if (on) {
      beginSpinUp();
    } else {
      stopShooterOnly();
    }
  }

  public boolean isPreSpin() {
    return m_preSpin;
  }

  // ------------------------------------------------------------------
  // 往回发射（RB 按住）
  // ------------------------------------------------------------------

  /** 和正常发射同一套逻辑，只是目标转速换成 Tunables.ejectRps。 */
  private void runEjectCycle() {
    setIntake(Constants.Dumper.kEjectIntakeDuty);
    runShotCycle(Tunables.ejectRps, Constants.Dumper.kEjectFeedDuty);
  }

  private void beginEject() {
    m_feedGate.reset(); // 每次重新按都要重新等上速，不能沿用上一发的锁存
    m_shotActive = true;
  }

  private void endEject() {
    m_shotActive = false;
    m_feedGate.reset();
    setFeed(0.0);
    setIntake(0.0);
    if (m_preSpin) {
      beginSpinUp();
    } else {
      stopShooterOnly();
    }
  }

  // ------------------------------------------------------------------
  // 停止 / 反转
  // ------------------------------------------------------------------

  public void stopAll() {
    m_shotActive = false;
    m_feedGate.reset();
    m_preSpin = false;
    m_targetRps = 0.0;
    setIntake(0.0);
    setFeed(0.0);
    m_shooter.setControl(m_shooterOut.withOutput(0.0));
  }

  /** 卡球：intake 和 feed 一起反转把球吐出来。 */
  public void reverseAll() {
    setIntake(Constants.Dumper.kUnjamDuty);
    setFeed(Constants.Dumper.kUnjamDuty);
  }

  // ------------------------------------------------------------------
  // 命令
  // ------------------------------------------------------------------

  /** 按住：收球。 */
  public Command intakeCommand() {
    return Commands.startEnd(this::startIntake, this::stopIntake, this).withName("Intake");
  }

  /** 手动发射：目标只读 Elastic 的 NormalRps。 */
  public Command shootCommand() {
    return shootCommand(() -> Tunables.shooterRps);
  }

  /** 固定自动发射：目标只读独立的 Auto Shooter Target Speed。 */
  public Command autoShootCommand() {
    return shootCommand(() -> Tunables.autoShooterRps)
        .beforeStarting(this::warnIfAutoShooterTargetZero)
        .withName("AutoShoot");
  }

  /**
   * 自动发射目标转速 <= 0 时，命令启动那一刻报一次警告：shooter 和 feed 都不会有输出。
   *
   * <p>挂在 {@code beforeStarting} 上，一次调度只报一次，不随周期重复刷屏；
   * 也不改用户填的设定值，想打出球就把 Elastic 的 Auto Shooter Target Speed 填成正数。
   */
  private void warnIfAutoShooterTargetZero() {
    if (autoShooterTargetNeedsWarning(Tunables.autoShooterRps)) {
      DriverStation.reportWarning(
          "Auto Shoot 目标转速 "
              + Tunables.autoShooterRps
              + " rps（<= 0）：shooter 与 feed 都不会有输出，这发自动发射不会送球。"
              + "请到 Elastic 的 Auto Shooter Target Speed 里填一个正转速。",
          false);
    }
  }

  /** 纯判断：自动发射目标 <= 0 时启动要报警告。抽出来是为了能单测。 */
  static boolean autoShooterTargetNeedsWarning(double targetRps) {
    return targetRps <= 0;
  }

  /** 按住：加速 -> 到速后送球发射。松手后若预起速仍开着，飞轮继续空转。 */
  private Command shootCommand(DoubleSupplier targetRps) {
    return Commands.run(() -> runShotCycle(targetRps.getAsDouble(), Tunables.feedDuty), this)
        .beforeStarting(() -> m_shotActive = true)
        .finallyDo(
            () -> {
              m_shotActive = false;
              m_feedGate.reset();
              setFeed(0.0);
              if (m_preSpin) {
                beginSpinUp();
              } else {
                stopShooterOnly();
              }
            })
        .withName("Shoot");
  }

  /** 按住：往回发射。同样先上速、到速后才送球，只是用 {@code kEjectRps}。 */
  public Command ejectCommand() {
    return Commands.run(this::runEjectCycle, this)
        .beforeStarting(this::beginEject)
        .finallyDo(this::endEject)
        .withName("Eject");
  }

  /** 按一次：切换飞轮预起速。开着的时候松手也会保持空转。 */
  public Command togglePreSpinCommand() {
    // 故意不加 subsystem 依赖：否则按 X 会打断正在进行的发射
    return Commands.runOnce(() -> setPreSpin(!m_preSpin)).withName("TogglePreSpin");
  }

  /**
   * 按住：反转吐球。
   *
   * <p>松手只停 intake 和 feed，飞轮和预起速保持原样——开着预起速吐完球，飞轮继续空转，
   * 接着按 RT 就能直接打。要同时停底盘和全部机构，按 B / Circle 走机器人的软件 E-Stop。
   */
  public Command unjamCommand() {
    return Commands.startEnd(this::reverseAll, this::stopIntake, this).withName("Unjam");
  }

  /** 只停 Dumper 的全部机构；不涉及底盘。手柄 B 的应急全停由 RobotContainer 另行绑定。 */
  public Command stopCommand() {
    return Commands.runOnce(this::stopAll, this).withName("StopDumper");
  }

  @Override
  public void periodic() {
    // 怠速运行时实时跟随面板的 IdleRps；发射 / 往回发射接管期间不碰它们的闭环目标。
    if (m_preSpin && !m_shotActive && m_targetRps != Tunables.preSpinRps) {
      beginSpinUp();
    }

    // 每周期重发跟随请求：follower 单独重启后会丢失控制请求，不重发它就不再跟随
    m_feedFollower.setControl(m_feedFollowerRequest);

    m_rpsPub.set(getShooterRps());
    m_targetPub.set(m_targetRps);
    m_atSpeedPub.set(isShooterAtSpeed());
    m_preSpinPub.set(m_preSpin);

    m_feedDutyPub.set(m_lastFeedDuty);
    m_feedLeaderVoltagePub.set(m_feedLeader.getMotorVoltage().getValueAsDouble());
    m_feedFollowerVoltagePub.set(m_feedFollower.getMotorVoltage().getValueAsDouble());
    m_feedLeaderSupplyPub.set(m_feedLeader.getSupplyCurrent().getValueAsDouble());
    m_feedFollowerSupplyPub.set(m_feedFollower.getSupplyCurrent().getValueAsDouble());
    m_feedLeaderStatorPub.set(m_feedLeader.getStatorCurrent().getValueAsDouble());
    m_feedFollowerStatorPub.set(m_feedFollower.getStatorCurrent().getValueAsDouble());
    m_feedLeaderConnectedPub.set(m_feedLeader.isConnected());
    m_feedFollowerConnectedPub.set(m_feedFollower.isConnected());
    m_shooterVoltagePub.set(m_shooter.getMotorVoltage().getValueAsDouble());
    m_shooterSupplyPub.set(m_shooter.getSupplyCurrent().getValueAsDouble());
    m_shooterStatorPub.set(m_shooter.getStatorCurrent().getValueAsDouble());
    m_shooterConnectedPub.set(m_shooter.isConnected());
  }
}
