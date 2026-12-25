package frc.robot.dashboard;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.networktables.BooleanEntry;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.BooleanTopic;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.DoubleTopic;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Tunables;
import frc.robot.auto.PathRecorder;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.DumperSubsystem;

/**
 * Elastic 调试面板的数据源。
 *
 * <p>所有 key 都在 {@code /Dashboard} 下面，Elastic 里直接按路径加 widget 就行：
 *
 * <ul>
 *   <li>只读的转速、误差：用 "Number" 或 "Text Display"
 *   <li>可改的参数：用 "Number Slider"（改完立刻生效，不用重新部署）
 * </ul>
 *
 * <p>可改参数每 20ms 从 NetworkTables 抄回 {@link Tunables}，所以面板上拖动滑块，
 * 机器人下一轮循环就会用新值。
 *
 * <p>手动飞轮目标转速、反卡球、自动飞轮目标转速和自动距离重启后保留。它们是
 * NetworkTables 的 persistent entry，机器人程序重启后上次存的值会还回来，面板上不用重调。
 * 其余可改参数重启后回到 {@code Constants} 里的默认值。
 */
public class DebugDashboard extends SubsystemBase {

  private static final String PREFIX = "/Dashboard/";

  private final DriveSubsystem m_drive;
  private final DumperSubsystem m_dumper;
  private final PathRecorder m_recorder;

  // ---- 只读：转速 ----
  private final DoublePublisher m_intakeRps = doublePub("Intake/RPS");
  private final DoublePublisher m_feedRps = doublePub("Feed/RPS");
  private final DoublePublisher m_shooterRps = doublePub("Shooter/RPS");
  private final DoublePublisher m_shooterTarget = doublePub("Shooter/TargetRps");
  private final DoublePublisher m_shooterError = doublePub("Shooter/ErrorRps");

  // ---- 只读：状态 ----
  private final BooleanPublisher m_shooterAtSpeed = boolPub("Shooter/AtSpeed");
  private final BooleanPublisher m_driveFlipped = boolPub("Drive/Flipped");
  private final BooleanPublisher m_recording = boolPub("Auto/Recording");
  private final DoublePublisher m_autoSlot = doublePub("Auto/Slot");

  // ---- 可改：三个手动飞轮设定（正常目标转速持久化，重启后保留）----
  private final DoubleEntry m_normalRps =
      persistentDoubleEntry("Shooter/Setpoint/NormalRps", Tunables.shooterRps);
  private final DoubleEntry m_ejectRps =
      doubleEntry("Shooter/Setpoint/EjectRps", Tunables.ejectRps);
  private final DoubleEntry m_idleRps =
      doubleEntry("Shooter/Setpoint/IdleRps", Tunables.preSpinRps);

  // ---- 可改：反卡球开关（持久化）----
  private final BooleanEntry m_antiJam =
      persistentBooleanEntry("Shooter/AntiJam", Tunables.antiJam);

  // ---- 可改：固定自动的独立设置 ----
  private final AutoEntries m_auto =
      publishAutoEntries(
          NetworkTableInstance.getDefault(),
          Tunables.autoShooterRps,
          Tunables.autoDriveDistanceMeters);

  // ---- 软件停止：不持久化，A-Stop 只停自动，E-Stop 停所有输出 ----
  private final BooleanEntry m_aStop = booleanEntry("Auto/AStop", false);
  private final BooleanEntry m_eStop = booleanEntry("EStop", false);

  // ---- 可改：机构出力 ----
  private final DoubleEntry m_feedDuty = doubleEntry("Dumper/FeedDuty", Tunables.feedDuty);
  private final DoubleEntry m_intakeDuty = doubleEntry("Dumper/IntakeDuty", Tunables.intakeDuty);

  public DebugDashboard(DriveSubsystem drive, DumperSubsystem dumper, PathRecorder recorder) {
    m_drive = drive;
    m_dumper = dumper;
    m_recorder = recorder;
  }

  private static DoublePublisher doublePub(String name) {
    return NetworkTableInstance.getDefault().getDoubleTopic(PREFIX + name).publish();
  }

  private static BooleanPublisher boolPub(String name) {
    return NetworkTableInstance.getDefault().getBooleanTopic(PREFIX + name).publish();
  }

  private static DoubleEntry doubleEntry(String name, double defaultValue) {
    return NetworkTableInstance.getDefault().getDoubleTopic(PREFIX + name).getEntry(defaultValue);
  }

  private static BooleanEntry booleanEntry(String name, boolean defaultValue) {
    return NetworkTableInstance.getDefault().getBooleanTopic(PREFIX + name).getEntry(defaultValue);
  }

  private static DoubleEntry persistentDoubleEntry(String name, double defaultValue) {
    return persistentDoubleEntry(NetworkTableInstance.getDefault(), name, defaultValue);
  }

  private static BooleanEntry persistentBooleanEntry(String name, boolean defaultValue) {
    return persistentBooleanEntry(NetworkTableInstance.getDefault(), name, defaultValue);
  }

  /**
   * 持久化的可写参数：先发布默认值，再标成 persistent，顺序不能反。
   *
   * <p>没发布过的 topic 标持久不生效，先标持久再发布也不生效——两种写法单测都试过，值都不会
   * 存盘。标好之后 NT 服务器会把这个值存盘，机器人程序重启时把上次的值还回来。
   *
   * <p>带实例参数的重载给单测用：在进程内起一个 NT 服务器，就能验证"重启后还在"。
   */
  static DoubleEntry persistentDoubleEntry(
      NetworkTableInstance inst, String name, double defaultValue) {
    DoubleTopic topic = inst.getDoubleTopic(PREFIX + name);
    DoubleEntry entry = topic.getEntry(defaultValue);
    entry.setDefault(defaultValue);
    topic.setPersistent(true);
    return entry;
  }

  static BooleanEntry persistentBooleanEntry(
      NetworkTableInstance inst, String name, boolean defaultValue) {
    BooleanTopic topic = inst.getBooleanTopic(PREFIX + name);
    BooleanEntry entry = topic.getEntry(defaultValue);
    entry.setDefault(defaultValue);
    topic.setPersistent(true);
    return entry;
  }

  record AutoEntries(DoubleEntry shooterRps, DoubleEntry driveDistanceMeters) {}

  static AutoEntries publishAutoEntries(
      NetworkTableInstance inst, double defaultShooterRps, double defaultDistanceMeters) {
    return new AutoEntries(
        persistentDoubleEntry(inst, "Auto/Setpoint/ShooterRps", defaultShooterRps),
        persistentDoubleEntry(inst, "Auto/Setpoint/DriveDistanceMeters", defaultDistanceMeters));
  }

  /** 面板抄回来的值非法（NaN / 无穷大）就保留代码里的上一个值。 */
  static double finiteOrDefault(double value, double fallback) {
    return Double.isFinite(value) ? value : fallback;
  }

  /** 飞轮转速再限制到 {@code kShooterMinRps} ~ {@code kShooterMaxRps}，防止手滑填出反向或超速。 */
  static double rpsOrDefault(double value, double fallback) {
    return MathUtil.clamp(
        finiteOrDefault(value, fallback),
        Constants.Dumper.kShooterMinRps,
        Constants.Dumper.kShooterMaxRps);
  }

  /** 自动距离限制到按场地几何算出的范围，负数由方向选择器表达。 */
  static double autoDriveDistanceOrDefault(double value, double fallback) {
    return MathUtil.clamp(
        finiteOrDefault(value, fallback), 0.0, Constants.Drive.kAutoDriveMaxDistanceMeters);
  }

  /** 出力类再限制到 0~1，防止手滑填出反向或超限的输出。 */
  static double dutyOrDefault(double value, double fallback) {
    return MathUtil.clamp(finiteOrDefault(value, fallback), 0.0, 1.0);
  }

  /**
   * 读回一个飞轮设定值；值被动过手脚（非法或越界）就把夹回来的值写回面板。
   *
   * @param entry 面板上的那个参数
   * @param previous 代码里的上一个值，面板上的值非法时用它
   */
  static double copyRps(DoubleEntry entry, double previous) {
    double requested = entry.get(previous);
    double sanitized = rpsOrDefault(requested, previous);
    if (sanitized != requested) {
      entry.set(sanitized);
    }
    return sanitized;
  }

  static double copyAutoDriveDistance(DoubleEntry entry, double previous) {
    double requested = entry.get(previous);
    double sanitized = autoDriveDistanceOrDefault(requested, previous);
    if (sanitized != requested) {
      entry.set(sanitized);
    }
    return sanitized;
  }

  public boolean isAStopRequested() {
    return m_aStop.get(false);
  }

  public boolean isEStopRequested() {
    return m_eStop.get(false);
  }

  /**
   * 手动 B / Circle 请求软件 E-Stop：与 Elastic 的 E-Stop 共用同一个锁存入口。
   *
   * <p>{@link frc.robot.Robot} 会在后续周期取消所有命令并停掉底盘与机构，直到 Disable 后在
   * Elastic 清除按钮才允许重新使能输出。
   */
  public void requestEStop() {
    m_eStop.set(true);
  }

  /** 出力参数被夹回 0~1 时同步写回面板，避免控件继续显示越界值。 */
  static double copyDuty(DoubleEntry entry, double previous) {
    double requested = entry.get(previous);
    double sanitized = dutyOrDefault(requested, previous);
    if (sanitized != requested) {
      entry.set(sanitized);
    }
    return sanitized;
  }

  @Override
  public void periodic() {
    // ---- 只读 ----
    m_intakeRps.set(m_dumper.getIntakeRps());
    m_feedRps.set(m_dumper.getFeedRps());

    double actual = m_dumper.getShooterRps();
    double target = m_dumper.getShooterTargetRps();
    m_shooterRps.set(actual);
    m_shooterTarget.set(target);
    m_shooterError.set(target - actual);
    m_shooterAtSpeed.set(m_dumper.isShooterAtSpeed());

    m_driveFlipped.set(m_drive.isDriveFlipped());
    m_recording.set(m_recorder.isRecording());
    m_autoSlot.set(m_recorder.getSlot());

    // ---- 可改参数：从面板抄回代码 ----
    // 面板上手滑填错（NaN、无穷大）不进电机，沿用上一个合法值；飞轮转速和自动距离分别
    // 夹到各自范围，出力类再限制到 0~1。被夹过的值写回面板，控件不会停在出界的位置上
    Tunables.shooterRps = copyRps(m_normalRps, Tunables.shooterRps);
    Tunables.ejectRps = copyRps(m_ejectRps, Tunables.ejectRps);
    Tunables.preSpinRps = copyRps(m_idleRps, Tunables.preSpinRps);
    Tunables.autoShooterRps = copyRps(m_auto.shooterRps(), Tunables.autoShooterRps);
    Tunables.autoDriveDistanceMeters =
        copyAutoDriveDistance(m_auto.driveDistanceMeters(), Tunables.autoDriveDistanceMeters);
    Tunables.feedDuty = copyDuty(m_feedDuty, Tunables.feedDuty);
    Tunables.intakeDuty = copyDuty(m_intakeDuty, Tunables.intakeDuty);
    Tunables.antiJam = m_antiJam.get(Tunables.antiJam);
  }
}
