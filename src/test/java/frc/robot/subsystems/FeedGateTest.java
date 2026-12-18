package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * 一发球里 feed 的出力决策（{@link FeedGate}）。
 *
 * <p>按周期喂给它"到没到速"，看它每一拍让 feed 出多少力。测的是行为：
 * 什么时候送、什么时候退、什么时候停。
 */
class FeedGateTest {

  private static final double kTargetRps = 65.0;
  private static final double kFeedDuty = 0.95;
  private static final double kAntiJamFeedDuty = -0.25;

  private final FeedGate m_gate = new FeedGate();

  @Test
  void antiJamOffWaitsForSpeedThenFeedsThroughDips() {
    assertEquals(0.0, step(false, false), "还没到速不送球");
    assertEquals(0.0, step(false, false));

    assertEquals(kFeedDuty, step(true, false), "第一次到速开始送球");
    assertTrue(m_gate.isLatched());

    assertEquals(kFeedDuty, step(false, false), "球撞上来掉速也接着送——单向锁存，不许改成实时判断");
    assertEquals(kFeedDuty, step(false, false));
    assertEquals(kFeedDuty, step(true, false));
  }

  @Test
  void antiJamOnBacksTheFeederOffUntilFirstAtSpeed() {
    assertEquals(kAntiJamFeedDuty, step(false, true), "反卡球打开：到速前 feed 反转，把球退离飞轮");
    assertEquals(kAntiJamFeedDuty, step(false, true));
    assertFalse(m_gate.isLatched());

    assertEquals(kFeedDuty, step(true, false), "开关中途关掉：一到速就正常送球");
    assertEquals(kFeedDuty, step(false, false));
  }

  @Test
  void antiJamOnHoldsTheFeederOnLaterDipsAndResumesAtSpeed() {
    step(false, true);
    assertEquals(kFeedDuty, step(true, true), "到速后正常送球");

    assertEquals(0.0, step(false, true), "上过速之后再掉速：停喂，等飞轮回到速（不反转）");
    assertTrue(m_gate.isLatched(), "掉速不清锁存：知道这一发已经上过速");

    assertEquals(kFeedDuty, step(true, true), "回到速接着送");
  }

  @Test
  void zeroTargetNeverFeedsAndDropsTheLatch() {
    assertEquals(kFeedDuty, step(true, false));

    assertEquals(
        0.0,
        m_gate.update(0.0, false, false, kFeedDuty, kAntiJamFeedDuty),
        "目标为 0：没有球可打，不往停着的飞轮里送");
    assertFalse(m_gate.isLatched(), "锁存要清掉，免得目标一回来就立刻接着送");

    assertEquals(
        0.0,
        m_gate.update(0.0, false, true, kFeedDuty, kAntiJamFeedDuty),
        "反卡球打开、目标为 0 也不反转");
    assertEquals(0.0, step(false, false), "目标回到 65 但还没到速：重新等一次上速");
    assertEquals(kFeedDuty, step(true, false));
  }

  @Test
  void resetForcesANewSpinUp() {
    assertEquals(kFeedDuty, step(true, false));

    m_gate.reset();

    assertFalse(m_gate.isLatched(), "松手 / 重新按下之后不能沿用上一发的锁存");
    assertEquals(0.0, step(false, false), "重新按下的第一拍没到速，不送球");
    assertEquals(kFeedDuty, step(true, false));
  }

  /** 跑一个周期：目标 65 rps，飞轮到没到速和反卡球开关由参数给。 */
  private double step(boolean atSpeed, boolean antiJam) {
    return m_gate.update(kTargetRps, atSpeed, antiJam, kFeedDuty, kAntiJamFeedDuty);
  }
}
