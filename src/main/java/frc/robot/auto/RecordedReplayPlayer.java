package frc.robot.auto;

import frc.robot.Constants;

/**
 * 回放整段录像的"大脑"：决定每个周期给底盘和机构各下发录像里的哪一帧。
 *
 * <p>纯逻辑、不碰硬件，行为由 {@code RecordedReplayPlayerTest} 锁住。
 *
 * <p>两条时间轴：
 *
 * <ul>
 *   <li>底盘按录像原时间轴走，不受等速影响；
 *   <li>机构（intake / feed / 飞轮）有自己的时间轴。飞轮没到速、送球被扣住的那一拍，
 *       机构时间轴原地等一拍，所以它会落后底盘；到速之后这一发从头完整放出来，而不是只剩尾巴
 * </ul>
 */
public final class RecordedReplayPlayer {

  /** 一个周期要下发的输出：底盘取原时间轴的帧，机构取机构时间轴的帧。 */
  public record Output(
      double leftOutput,
      double rightOutput,
      double intakeDuty,
      double feedDuty,
      double shooterRps) {}

  /** 机构时间轴落后底盘的时间（秒）。 */
  private double m_mechLag = 0.0;

  /** 上一次 update 的时刻（秒）；-1 表示还没开始。 */
  private double m_lastTime = -1.0;

  /** 本次发射开始等速的时刻（秒）；-1 表示没在等。 */
  private double m_spinUpStart = -1.0;

  /** 本次发射是否已经放行送球。 */
  private boolean m_feedArmed = false;

  /** 上一个机构帧的飞轮目标转速（rps），用来发现"怠速 -> 发射"的切换。 */
  private double m_lastTargetRps = 0.0;

  /**
   * 每个周期调用一次。
   *
   * @param now 回放经过的时间（秒）
   * @param path 要重放的录像
   * @param shooterRpsActual 飞轮当前实测转速（rps）
   * @return 这个周期要下发的输出
   */
  public Output update(double now, RecordedPath path, double shooterRpsActual) {
    double dt = m_lastTime < 0 ? 0.0 : Math.max(0.0, now - m_lastTime);
    m_lastTime = now;

    // 底盘走完之后如果只剩机构在补，就停住，不再吃最后一帧的输出往前冲
    boolean driveDone = now >= path.getTotalTime() && m_mechLag > 0;
    RecordedPath.Sample drive = path.sampleAt(now);

    RecordedPath.Sample mech = path.sampleAt(now - m_mechLag);
    boolean holding = shouldHoldFeed(now, mech.shooterRps(), shooterRpsActual, mech.feedDuty());
    if (holding) {
      // 这一拍在等飞轮到速：机构的时间轴原地等一拍
      m_mechLag += dt;
    }

    return new Output(
        driveDone ? 0.0 : drive.leftOutput(),
        driveDone ? 0.0 : drive.rightOutput(),
        mech.intakeDuty(),
        holding ? 0.0 : mech.feedDuty(),
        mech.shooterRps());
  }

  /** 整段是否放完：机构时间轴落后了多少，整段就要多放多久。 */
  public boolean isFinished(double now, RecordedPath path) {
    return now >= path.getTotalTime() + m_mechLag;
  }

  /**
   * 这一拍要不要扣住送球。
   *
   * <p>目标转速每往上跳一次（比如 怠速 -&gt; 发射）就重新等一次到速，最多等
   * {@code kRecordedSpinUpTimeoutSec}。只在"目标从 0 变成非 0"时等一次是不够的：
   * 开着预起速录的录像目标一直非 0，飞轮一到怠速就会永久放行，后面每一发都不等速。
   *
   * <p>只认"往上跳"：往回落（松开 RT）不算新的一发，不然松手那一拍会被白白扣住。
   */
  private boolean shouldHoldFeed(double now, double targetRps, double actualRps, double feedDuty) {
    if (!Double.isFinite(targetRps) || targetRps <= 0) {
      m_spinUpStart = -1.0;
      m_feedArmed = false;
      m_lastTargetRps = 0.0;
      return false;
    }

    boolean targetRose = targetRps > m_lastTargetRps + Constants.Dumper.kShooterToleranceRps;
    if (m_spinUpStart < 0 || targetRose) {
      m_spinUpStart = now;
      m_feedArmed = false;
    }
    m_lastTargetRps = targetRps;

    boolean atSpeed = Math.abs(actualRps - targetRps) <= Constants.Dumper.kShooterToleranceRps;
    boolean timedOut = now - m_spinUpStart >= Constants.Dumper.kRecordedSpinUpTimeoutSec;
    if (atSpeed || timedOut) {
      m_feedArmed = true;
    }
    return feedDuty > 0 && !m_feedArmed;
  }
}
