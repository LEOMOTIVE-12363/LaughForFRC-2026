package frc.robot.subsystems;

/**
 * 一发球里"feed 这一拍出多少力"的决策。纯逻辑、不碰硬件，行为由 {@code FeedGateTest} 锁住。
 *
 * <p>每个周期把飞轮到没到速告诉它，它回答 feed 的出力：
 *
 * <ul>
 *   <li><b>反卡球关着（默认）</b>：单向锁存——只在第一次到速时放行，之后掉速也继续送球，
 *       直到 {@link #reset()}。球撞上发射轮会瞬间掉速，按"实时到速"来判断 feed 会一顿一顿地
 *       送球，所以关着的时候不要把它改成实时判断
 *   <li><b>反卡球打开</b>：还没到速时 feed 反转，把球退离正在加速的飞轮；上过速之后再掉速
 *       就停喂，等飞轮回到速再接着送
 *   <li><b>目标转速为 0</b>：没有球可打，feed 不动，锁存清掉——免得往停着的飞轮里送球
 * </ul>
 */
public final class FeedGate {

  /** 上过速的锁存：只在第一次到速时置位。 */
  private boolean m_latched = false;

  /** 每次重新按发射键时清掉，不能沿用上一发的锁存。 */
  public void reset() {
    m_latched = false;
  }

  public boolean isLatched() {
    return m_latched;
  }

  /**
   * 这一拍 feed 的出力。
   *
   * @param targetRps 这一发的飞轮目标转速（rps），0 表示没有球可打
   * @param atSpeed 飞轮现在是否到速
   * @param antiJam 反卡球开关（Elastic 上的 Anti-Jam）
   * @param feedDuty 正常送球的出力
   * @param antiJamFeedDuty 反卡球打开、还没到速时 feed 的出力（负值 = 反转）
   * @return feed 这一拍的出力
   */
  public double update(
      double targetRps, boolean atSpeed, boolean antiJam, double feedDuty, double antiJamFeedDuty) {
    if (targetRps <= 0.0) {
      m_latched = false;
      return 0.0;
    }

    if (!m_latched && atSpeed) {
      m_latched = true;
    }

    if (atSpeed) {
      return feedDuty;
    }
    if (!antiJam) {
      return m_latched ? feedDuty : 0.0;
    }
    return m_latched ? 0.0 : antiJamFeedDuty;
  }
}
