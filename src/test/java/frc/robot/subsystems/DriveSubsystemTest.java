package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

/** 原地转向的弧长换算是纯数学，单独拿出来测，不用碰硬件。 */
class DriveSubsystemTest {

  private static final double kEpsilon = 1e-9;

  @Test
  void rightTurnIsPositiveArc() {
    // 半轮距 0.3 米转 90 度：四分之一圈 = 0.3 * π / 2
    assertEquals(0.3 * Math.PI / 2, DriveSubsystem.turnArcMeters(90.0, 0.60, false), kEpsilon);
  }

  @Test
  void leftTurnIsNegativeArc() {
    assertEquals(-0.3 * Math.PI / 4, DriveSubsystem.turnArcMeters(-45.0, 0.60, false), kEpsilon);
  }

  @Test
  void invertTurnMirrorsBothDirections() {
    // 开了镜像：同一个"向右转 90 度"的指令，左右轮走反方向
    assertEquals(-0.3 * Math.PI / 2, DriveSubsystem.turnArcMeters(90.0, 0.60, true), kEpsilon);
    assertEquals(0.3 * Math.PI / 2, DriveSubsystem.turnArcMeters(-90.0, 0.60, true), kEpsilon);
  }
}
