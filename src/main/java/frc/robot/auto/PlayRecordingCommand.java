package frc.robot.auto;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.DumperSubsystem;
import java.util.function.IntSupplier;

/**
 * 重放 {@link PathRecorder} 录下来的整段动作（底盘 + intake + feed + 飞轮）。
 *
 * <p>路径文件是在 {@link #initialize()} 里现读的，所以"录完不用重启"：
 * 录完直接进自动就能跑。
 *
 * <p>什么时候放哪一帧、送球前怎么等飞轮到速，全在 {@link RecordedReplayPlayer} 里；
 * 这个命令只负责读文件、掐时间、把结果下发给子系统。
 */
public class PlayRecordingCommand extends Command {

  private final DriveSubsystem m_drive;
  private final DumperSubsystem m_dumper;
  private final Timer m_timer = new Timer();
  private final IntSupplier m_slotSupplier;

  /** 决定每一拍放哪一帧；每次开始回放都新建，不沿用上一次的状态。 */
  private RecordedReplayPlayer m_player = new RecordedReplayPlayer();

  /** 启动时解析出来的槽位。 */
  private int m_slot = 1;

  /** 为空表示没有可用的录制文件（没录过、或者文件是空的），此时命令立刻结束、机器人不动。 */
  private RecordedPath m_path;

  /** 固定槽位。 */
  public PlayRecordingCommand(DriveSubsystem drive, DumperSubsystem dumper, int slot) {
    this(drive, dumper, () -> slot);
  }

  /** 运行时再决定槽位：自动开始时读一次，用于"十字键选哪条就跑哪条"。 */
  public PlayRecordingCommand(
      DriveSubsystem drive, DumperSubsystem dumper, IntSupplier slotSupplier) {
    m_drive = drive;
    m_dumper = dumper;
    m_slotSupplier = slotSupplier;
    addRequirements(drive, dumper);
  }

  @Override
  public void initialize() {
    m_slot = m_slotSupplier.getAsInt();
    m_path = RecordedPath.loadDefault(m_slot);
    m_player = new RecordedReplayPlayer();
    m_timer.restart();

    if (m_path == null) {
      DriverStation.reportWarning(
          "槽位 " + m_slot + " 没有可用的录制路径：先按十字键选槽位，再按 ↓ 录一整段。", false);
      return;
    }
    System.out.printf(
        "[PlayRecording] 载入槽位 %d：%.1f 秒 / %d 帧%n",
        m_slot, m_path.getTotalTime(), m_path.size());
  }

  @Override
  public void execute() {
    if (m_path == null) {
      return;
    }
    RecordedReplayPlayer.Output out =
        m_player.update(m_timer.get(), m_path, m_dumper.getShooterRps());
    m_drive.setRawOutputs(out.leftOutput(), out.rightOutput());
    m_dumper.applyRecorded(out.intakeDuty(), out.feedDuty(), out.shooterRps());
  }

  @Override
  public boolean isFinished() {
    return m_path == null || m_player.isFinished(m_timer.get(), m_path);
  }

  @Override
  public void end(boolean interrupted) {
    m_drive.stop();
    m_dumper.stopAll();
  }
}
