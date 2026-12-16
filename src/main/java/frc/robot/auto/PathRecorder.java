package frc.robot.auto;

import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.DumperSubsystem;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

/**
 * "自己开一圈，就是自动"的录制器。
 *
 * <p>工作方式：teleop 里按一下十字键 ↓ 开始录，正常开车，再按一下 ↓ 停止并把
 * {@code /home/lvuser/auto_recording_<槽位>.csv} 写盘（槽位用十字键 ←/↑/→ 选）。
 * 之后在自动里选 "Recorded (D-pad)" 就会重放十字键当前选中的那一条。
 *
 * <p>它只采样、不驱动机器人，所以不需要占用底盘子系统，开着的时候手动驾驶完全正常。
 */
public class PathRecorder extends SubsystemBase {

  /** 自动阶段的时长（秒）。 */
  private static final double kAutoPeriodSeconds = 15.0;

  /**
   * 录制时长上限（秒），到上限自动停止并保存。
   *
   * <p>比自动阶段短 {@link Constants.Dumper#kRecordedSpinUpTimeoutSec}：回放时每一发都要等飞轮
   * 到速，等的时间不计入录像时长，录满上限的录像才放得完。
   */
  static final double kMaxRecordSeconds =
      kAutoPeriodSeconds - Constants.Dumper.kRecordedSpinUpTimeoutSec;

  /** 槽位数量：十字键左/上/右分别对应 1/2/3。 */
  public static final int kSlots = 3;

  private final DriveSubsystem m_drive;
  private final DumperSubsystem m_dumper;
  private final List<double[]> m_frames = new ArrayList<>();

  private boolean m_recording = false;
  private double m_startTime = 0.0;
  private int m_savedFrames = 0;
  private int m_slot = 1;

  private final BooleanPublisher m_recordingPub =
      NetworkTableInstance.getDefault().getBooleanTopic("/Recorder/Recording").publish();
  private final DoublePublisher m_elapsedPub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Recorder/ElapsedSeconds").publish();
  private final DoublePublisher m_framesPub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Recorder/Frames").publish();
  private final DoublePublisher m_slotPub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Recorder/Slot").publish();

  public PathRecorder(DriveSubsystem drive, DumperSubsystem dumper) {
    m_drive = drive;
    m_dumper = dumper;
  }

  // ------------------------------------------------------------------
  // 控制
  // ------------------------------------------------------------------

  public void toggle() {
    if (m_recording) {
      stopAndSave();
    } else if (DriverStation.isTeleopEnabled()) {
      start();
    } else {
      System.out.println("[PathRecorder] 只能在 teleop 使能时开始录制");
    }
  }

  public void start() {
    m_frames.clear();
    m_startTime = Timer.getFPGATimestamp();
    m_recording = true;
    System.out.printf("[PathRecorder] 开始录制（槽位 %d）%n", m_slot);
  }

  /** 选槽位。录制中不允许切换，避免存到一半换文件。 */
  public void selectSlot(int slot) {
    if (slot < 1 || slot > kSlots) {
      return;
    }
    if (m_recording) {
      System.out.println("[PathRecorder] 录制中不能切换槽位");
      return;
    }
    m_slot = slot;
    System.out.println("[PathRecorder] 当前槽位: " + m_slot);
  }

  public int getSlot() {
    return m_slot;
  }

  public void stopAndSave() {
    if (!m_recording) {
      return;
    }
    m_recording = false;

    if (m_frames.size() < 2) {
      System.out.println("[PathRecorder] 帧数太少，丢弃");
      return;
    }

    RecordedPath path = RecordedPath.fromFrames(m_frames);
    try {
      path.save(RecordedPath.writePath(m_slot));
      m_savedFrames = path.size();
      System.out.printf(
          "[PathRecorder] 已保存槽位 %d：%d 帧 / %.1f 秒 -> %s%n",
          m_slot, path.size(), path.getTotalTime(), RecordedPath.writePath(m_slot));
    } catch (IOException e) {
      DriverStation.reportError("[PathRecorder] 保存失败: " + e.getMessage(), false);
    }
  }

  public boolean isRecording() {
    return m_recording;
  }

  public int getSavedFrames() {
    return m_savedFrames;
  }

  // ------------------------------------------------------------------

  @Override
  public void periodic() {
    if (m_recording) {
      double elapsed = Timer.getFPGATimestamp() - m_startTime;

      // 两种情况自动收尾：离开 teleop（比如 disable）、或者录到时长上限
      if (!DriverStation.isTeleopEnabled() || elapsed >= kMaxRecordSeconds) {
        if (DriverStation.isTeleopEnabled()) {
          System.out.printf("[PathRecorder] 录到 %.0f 秒上限，自动停止并保存%n", kMaxRecordSeconds);
        }
        stopAndSave();
      } else {
        m_frames.add(
            new double[] {
              elapsed,
              m_drive.getLeftOutput(),
              m_drive.getRightOutput(),
              m_dumper.getIntakeDuty(),
              m_dumper.getFeedDuty(),
              m_dumper.getShooterTargetRps()
            });
      }
    }

    double elapsedNow = m_recording ? Timer.getFPGATimestamp() - m_startTime : 0.0;
    m_recordingPub.set(m_recording);
    m_elapsedPub.set(elapsedNow);
    m_framesPub.set(m_recording ? m_frames.size() : m_savedFrames);
    m_slotPub.set(m_slot);
  }
}
