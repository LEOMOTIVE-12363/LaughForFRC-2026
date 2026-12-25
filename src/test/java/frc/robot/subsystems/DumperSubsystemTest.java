package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.Constants;
import org.junit.jupiter.api.Test;

/**
 * 自动发射目标转速 <= 0 时启动要报警告，这个边界判断是纯逻辑，单独抽出来测，不用碰硬件。
 *
 * <p>警告本身在命令启动时只发一次（{@code beforeStarting}），报告走 Driver Station，
 * 属于硬件绑定路径，按现有桌面测试体系只能代码走查。
 */
class DumperSubsystemTest {

  @Test
  void zeroAutoShooterTargetNeedsWarning() {
    assertTrue(DumperSubsystem.autoShooterTargetNeedsWarning(0.0));
  }

  @Test
  void negativeAutoShooterTargetNeedsWarning() {
    assertTrue(DumperSubsystem.autoShooterTargetNeedsWarning(-12.5));
  }

  @Test
  void positiveAutoShooterTargetDoesNotNeedWarning() {
    assertFalse(DumperSubsystem.autoShooterTargetNeedsWarning(65.0));
  }

  @Test
  void onlyFinitePositiveTargetsAreCommandedToTheVelocityLoop() {
    assertEquals(65.0, DumperSubsystem.sanitizeShooterTargetRps(65.0));
    assertEquals(0.0, DumperSubsystem.sanitizeShooterTargetRps(0.0), "目标 0 应该真正停机");
    assertEquals(0.0, DumperSubsystem.sanitizeShooterTargetRps(-30.0), "负目标不能反转发射轮");
    assertEquals(0.0, DumperSubsystem.sanitizeShooterTargetRps(Double.NaN));
    assertEquals(
        0.0,
        DumperSubsystem.sanitizeShooterTargetRps(Double.POSITIVE_INFINITY),
        "无穷大不能进速度环");
  }

  @Test
  void preSpinStaysBelowEveryFiringTargetsAtSpeedBand() {
    double feedThreshold = Constants.Dumper.kShooterToleranceRps;
    assertTrue(
        Constants.Dumper.kPreSpinRps + feedThreshold < Constants.Dumper.kShooterRps,
        "怠速不能让手动发射一开始就落在到速容差内");
    assertTrue(
        Constants.Dumper.kPreSpinRps + feedThreshold < Constants.Dumper.kEjectRps,
        "怠速也不能让往回发射一开始就落在到速容差内");
    assertTrue(
        Constants.Dumper.kPreSpinRps + feedThreshold < Constants.Dumper.kAutoShooterRps,
        "怠速也不能让固定自动发射一开始就落在到速容差内");
  }

  @Test
  void feedHasPositiveProtectiveCurrentLimitsAndReducedDuty() {
    assertTrue(Constants.Dumper.kFeedStatorLimit > 0.0, "feed 定子限流必须启用为正值");
    assertTrue(Constants.Dumper.kFeedSupplyLimit > 0.0, "feed 供电限流必须启用为正值");
    assertTrue(
        Constants.Dumper.kFeedSupplyLimit < Constants.Dumper.kFeedStatorLimit,
        "供电限流应低于定子限流，优先保护电池");
    assertTrue(
        Constants.Dumper.kFeedDuty > 0.0 && Constants.Dumper.kFeedDuty < 0.95,
        "堵转调参后正常送球占空比应从 0.95 下调且保持正向");
    assertTrue(
        Constants.Dumper.kEjectFeedDuty > 0.0 && Constants.Dumper.kEjectFeedDuty < 0.70,
        "往回发射占空比应下调且保持正向");
  }
}
