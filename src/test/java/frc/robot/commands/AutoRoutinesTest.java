package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

/** 自动行驶方向只改变距离符号，不改变驾驶员选择的距离大小。 */
class AutoRoutinesTest {

  @Test
  void forwardKeepsTheSelectedDistancePositive() {
    assertEquals(1.8, AutoRoutines.DriveDirection.FORWARD.signedDistance(1.8));
  }

  @Test
  void backwardMakesTheSelectedDistanceNegative() {
    assertEquals(-1.8, AutoRoutines.DriveDirection.BACKWARD.signedDistance(1.8));
  }
}
