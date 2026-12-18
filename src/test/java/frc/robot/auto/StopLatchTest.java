package frc.robot.auto;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** Elastic A-Stop / E-Stop 共用的锁存与复位行为。 */
class StopLatchTest {

  @Test
  void noRequestAllowsTheAutoToRun() {
    assertFalse(new StopLatch().update(false));
  }

  @Test
  void aStopStaysLatchedAfterTheButtonIsCleared() {
    StopLatch stop = new StopLatch();
    assertTrue(stop.update(true));
    assertTrue(stop.update(false), "已取消的自动不能因为按钮弹回而重新运行");
  }

  @Test
  void eStopRequiresADisabledReset() {
    StopLatch stop = new StopLatch();
    assertTrue(stop.update(true));
    assertTrue(stop.update(false), "仍使能时清按钮不能让 E-Stop 自动复位");

    stop.reset(false);
    assertFalse(stop.update(false), "Disable 后清掉按钮才允许复位");
  }

  @Test
  void anotherAutoUsesTheCurrentButtonState() {
    StopLatch stop = new StopLatch();
    stop.update(true);
    stop.reset(false);
    assertFalse(stop.update(false), "按钮已清除时，下一次自动可以运行");

    stop.reset(true);
    assertTrue(stop.update(false), "下一次自动开始时按钮仍按着，就不能启动");
  }
}
