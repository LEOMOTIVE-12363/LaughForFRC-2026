package frc.robot.auto;

/** 面板停止请求的锁存；复位时机由 A-Stop / E-Stop 各自的生命周期决定。 */
public final class StopLatch {
  private boolean m_stopped = false;

  public void reset(boolean requested) {
    m_stopped = requested;
  }

  public boolean update(boolean requested) {
    m_stopped |= requested;
    return m_stopped;
  }
}
