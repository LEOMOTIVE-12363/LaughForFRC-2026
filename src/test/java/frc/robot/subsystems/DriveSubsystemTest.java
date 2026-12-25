package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.Constants;
import org.junit.jupiter.api.Test;

/** 原地转向弧长换算和换头后的驾驶输入极性都是纯数学，单独拿出来测，不用碰硬件。 */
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

  @Test
  void normalHeadingKeepsForwardAndRightTurnSigns() {
    DriveSubsystem.DriveInputs inputs = DriveSubsystem.applyDriveDirection(0.7, 0.3, false);
    assertEquals(0.7, inputs.forward(), kEpsilon);
    assertEquals(0.3, inputs.turn(), kEpsilon);
  }

  @Test
  void flippedToIntakeHeadReversesForwardButKeepsRightTurnClockwise() {
    // 以 intake 为头时，驾驶员面向车尾：往前推导车向 shooter 方向走（相对原前进为负）。
    // 右推摇杆仍然要求顺时针右转，因此 turn 必须保持正号，不能跟着 forward 一起取反。
    DriveSubsystem.DriveInputs inputs = DriveSubsystem.applyDriveDirection(0.7, 0.3, true);
    assertEquals(-0.7, inputs.forward(), kEpsilon, "换头后只反转前进/后退");
    assertEquals(0.3, inputs.turn(), kEpsilon, "换头后右转仍应为正（顺时针），不能反向");

    DriveSubsystem.DriveInputs leftTurn = DriveSubsystem.applyDriveDirection(-0.5, -0.4, true);
    assertEquals(0.5, leftTurn.forward(), kEpsilon);
    assertEquals(-0.4, leftTurn.turn(), kEpsilon, "换头后左推摇杆仍应逆时针左转");
  }

  @Test
  void chassisCurrentLimitsRestoreTorqueAfterStallFeedback() {
    assertTrue(
        Constants.Drive.kStatorCurrentLimit >= 100.0,
        "实车反馈 80A 定子 / 45A 供电仍堵转，定子上限至少到 100A");
    assertTrue(
        Constants.Drive.kSupplyCurrentLimit >= 55.0,
        "低速堵转时供电限流是瓶颈，每侧至少到 55A 才提供更多扭矩");
    assertTrue(
        Constants.Drive.kSupplyCurrentLimit < Constants.Drive.kStatorCurrentLimit,
        "供电保护仍应低于定子扭矩电流上限");
  }
}
