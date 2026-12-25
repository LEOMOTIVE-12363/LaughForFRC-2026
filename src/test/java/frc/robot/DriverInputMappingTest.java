package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

/** 手柄原始轴到差速驾驶输入的符号映射，不依赖 HAL，桌面 JVM 可直接运行。 */
class DriverInputMappingTest {

  @Test
  void driverAxesMapUpToForwardAndRightStickRightToRightTurn() {
    RobotContainer.ArcadeInputs forward = RobotContainer.arcadeInputs(-1.0, 0.0);
    assertEquals(1.0, forward.forward(), 0.0, "左摇杆上推（axis = -1）应该前进");
    assertEquals(0.0, forward.turn(), 0.0);

    RobotContainer.ArcadeInputs rightTurn = RobotContainer.arcadeInputs(0.0, 1.0);
    assertEquals(0.0, rightTurn.forward(), 0.0);
    assertEquals(1.0, rightTurn.turn(), 0.0, "右摇杆右推（axis = +1）应该给出正转向，不能再取反");

    RobotContainer.ArcadeInputs reverseLeft = RobotContainer.arcadeInputs(0.5, -0.4);
    assertEquals(-0.5, reverseLeft.forward(), 0.0, "左摇杆下拉应该后退");
    assertEquals(-0.4, reverseLeft.turn(), 0.0, "右摇杆左推应该左转");
  }
}
