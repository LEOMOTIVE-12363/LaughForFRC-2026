package frc.robot.dashboard;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

/** 面板抄回来的参数怎么清洗（{@link DebugDashboard} 里的两个纯函数）。 */
class DebugDashboardTest {

  @Test
  void finiteValueIsPassedThrough() {
    assertEquals(72.5, DebugDashboard.finiteOrDefault(72.5, 65.0));
    assertEquals(0.0, DebugDashboard.finiteOrDefault(0.0, 65.0));
    assertEquals(-4.0, DebugDashboard.finiteOrDefault(-4.0, 65.0));
  }

  @Test
  void nonFiniteValueFallsBackToThePreviousOne() {
    assertEquals(65.0, DebugDashboard.finiteOrDefault(Double.NaN, 65.0));
    assertEquals(65.0, DebugDashboard.finiteOrDefault(Double.POSITIVE_INFINITY, 65.0));
    assertEquals(65.0, DebugDashboard.finiteOrDefault(Double.NEGATIVE_INFINITY, 65.0));
  }

  @Test
  void dutyIsClampedToZeroToOne() {
    assertEquals(1.0, DebugDashboard.dutyOrDefault(1.5, 0.95));
    assertEquals(0.0, DebugDashboard.dutyOrDefault(-0.3, 0.95), "出力不该被填成反向");
    assertEquals(0.7, DebugDashboard.dutyOrDefault(0.7, 0.95));
    assertEquals(0.95, DebugDashboard.dutyOrDefault(Double.NaN, 0.95));
  }
}
