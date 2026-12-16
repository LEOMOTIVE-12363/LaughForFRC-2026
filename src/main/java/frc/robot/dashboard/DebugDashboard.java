package frc.robot.dashboard;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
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
 * 机器人下一轮循环就会用新值。重启后回到 {@code Constants} 里的默认值。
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

  // ---- 可改：三个飞轮设定 ----
  private final DoubleEntry m_normalRps =
      doubleEntry("Shooter/Setpoint/NormalRps", Tunables.shooterRps);
  private final DoubleEntry m_ejectRps =
      doubleEntry("Shooter/Setpoint/EjectRps", Tunables.ejectRps);
  private final DoubleEntry m_idleRps =
      doubleEntry("Shooter/Setpoint/IdleRps", Tunables.preSpinRps);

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

  /** 面板抄回来的值非法（NaN / 无穷大）就保留代码里的上一个值。 */
  static double finiteOrDefault(double value, double fallback) {
    return Double.isFinite(value) ? value : fallback;
  }

  /** 出力类再限制到 0~1，防止手滑填出反向或超限的输出。 */
  static double dutyOrDefault(double value, double fallback) {
    return MathUtil.clamp(finiteOrDefault(value, fallback), 0.0, 1.0);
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
    // 面板上手滑填错（NaN、无穷大）不进电机，沿用上一个合法值；出力类再限制到 0~1
    Tunables.shooterRps =
        finiteOrDefault(m_normalRps.get(Tunables.shooterRps), Tunables.shooterRps);
    Tunables.ejectRps = finiteOrDefault(m_ejectRps.get(Tunables.ejectRps), Tunables.ejectRps);
    Tunables.preSpinRps = finiteOrDefault(m_idleRps.get(Tunables.preSpinRps), Tunables.preSpinRps);
    Tunables.feedDuty = dutyOrDefault(m_feedDuty.get(Tunables.feedDuty), Tunables.feedDuty);
    Tunables.intakeDuty = dutyOrDefault(m_intakeDuty.get(Tunables.intakeDuty), Tunables.intakeDuty);
  }
}
