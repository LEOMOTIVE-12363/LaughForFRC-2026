package frc.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.wpilibj.event.EventLoop;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * 「收球让路」的按键组合（{@link RobotContainer#intakeTrigger}）。
 *
 * <p>不碰硬件：手柄是几个可改的布尔值，机构只记下哪些动作正在跑。调度器和触发器用真的
 * WPILib 实现，所以测到的是按键绑定的真实行为——边沿触发、打断、松手后恢复。
 * 桌面上没有 Driver Station，机器人算 disabled，命令一律设成 ignoringDisable 才跑得起来。
 */
class RobotContainerTest {

  /** 假机构：四个动作各自记下"现在是不是我在跑"。 */
  private static final class Rig {
    boolean intake;
    boolean shoot;
    boolean eject;
    boolean unjam;
  }

  /** 假手柄：按键状态由测试直接改。 */
  private static final class FakeDriver {
    boolean leftTrigger;
    boolean rightTrigger;
    boolean rightBumper;
    boolean y;
    boolean b;
    boolean x;
    boolean ps4Layout;
  }

  private final CommandScheduler m_scheduler = CommandScheduler.getInstance();
  private final Rig m_rig = new Rig();
  private final FakeDriver m_driver = new FakeDriver();
  private final Subsystem m_dumper = new Subsystem() {};

  @BeforeEach
  void bindLikeRobotContainer() {
    // 每个测试一套新的按键轮询，上一个测试的绑定不再被轮询
    EventLoop loop = new EventLoop();
    m_scheduler.setActiveButtonLoop(loop);

    Trigger leftTrigger = button(() -> m_driver.leftTrigger, loop);
    Trigger shooting = button(() -> m_driver.rightTrigger, loop);
    Trigger ejecting = button(() -> m_driver.rightBumper, loop);
    Trigger unjamming = button(() -> m_driver.y, loop);
    Trigger stop = button(() -> m_driver.b, loop);

    // 绑定顺序和 RobotContainer.configureBindings() 一致；命令的形状照 DumperSubsystem 的真命令
    RobotContainer.intakeTrigger(leftTrigger, shooting, ejecting, unjamming)
        .whileTrue(
            Commands.startEnd(() -> m_rig.intake = true, () -> m_rig.intake = false, m_dumper)
                .ignoringDisable(true));
    shooting.whileTrue(
        Commands.run(() -> m_rig.shoot = true, m_dumper)
            .finallyDo(() -> m_rig.shoot = false)
            .ignoringDisable(true));
    ejecting.whileTrue(
        Commands.run(() -> m_rig.eject = true, m_dumper)
            .finallyDo(() -> m_rig.eject = false)
            .ignoringDisable(true));
    unjamming.whileTrue(
        Commands.startEnd(() -> m_rig.unjam = true, () -> m_rig.unjam = false, m_dumper)
            .ignoringDisable(true));
    stop.onTrue(Commands.runOnce(() -> {}, m_dumper).ignoringDisable(true));

    // 先空跑一拍，此时什么都没按
    step();
  }

  @AfterEach
  void stopEverything() {
    m_scheduler.cancelAll();
  }

  @Test
  void intakeYieldsToShootAndResumesWhenReleased() {
    m_driver.leftTrigger = true;
    step();
    assertTrue(m_rig.intake, "按住 LT 应该收球");

    m_driver.rightTrigger = true;
    step();
    assertFalse(m_rig.intake, "发射按住时收球应该让路");
    assertTrue(m_rig.shoot, "发射应该在跑");

    m_driver.rightTrigger = false;
    step();
    assertFalse(m_rig.shoot, "松开 RT 应该停发射");
    assertTrue(m_rig.intake, "LT 还按着，松开 RT 后收球应该自动恢复");

    m_driver.leftTrigger = false;
    step();
    assertFalse(m_rig.intake, "松开 LT 应该停收球");
  }

  @Test
  void pressingIntakeMidShotDoesNotInterruptTheShot() {
    m_driver.rightTrigger = true;
    step();
    assertTrue(m_rig.shoot);

    m_driver.leftTrigger = true;
    step();
    step();
    assertTrue(m_rig.shoot, "发射按住时按 LT 不该打断发射");
    assertFalse(m_rig.intake, "发射按住时按 LT 不该收球");

    m_driver.rightTrigger = false;
    step();
    assertFalse(m_rig.shoot, "松开 RT 应该停发射");
    assertTrue(m_rig.intake, "发射一松开，LT 还按着就开始收球");
  }

  @Test
  void intakeYieldsToEjectAndUnjamTheSameWay() {
    m_driver.leftTrigger = true;
    step();
    assertTrue(m_rig.intake);

    m_driver.rightBumper = true;
    step();
    assertFalse(m_rig.intake, "往回发射按住时收球应该让路");
    assertTrue(m_rig.eject, "往回发射应该在跑");
    m_driver.rightBumper = false;
    step();
    assertFalse(m_rig.eject, "松开 RB 应该停往回发射");
    assertTrue(m_rig.intake, "松开 RB 后收球应该自动恢复");

    m_driver.y = true;
    step();
    assertFalse(m_rig.intake, "吐球按住时收球应该让路");
    assertTrue(m_rig.unjam, "吐球应该在跑");
    m_driver.y = false;
    step();
    assertFalse(m_rig.unjam, "松开 Y 应该停吐球");
    assertTrue(m_rig.intake, "松开 Y 后收球应该自动恢复");
  }

  @Test
  void stopButtonNeedsLeftTriggerPressedAgain() {
    m_driver.leftTrigger = true;
    step();
    assertTrue(m_rig.intake);

    m_driver.b = true;
    step();
    assertFalse(m_rig.intake, "B 应该停掉收球");

    m_driver.b = false;
    step();
    step();
    assertFalse(m_rig.intake, "全停之后收球不会自己恢复");

    m_driver.leftTrigger = false;
    step();
    m_driver.leftTrigger = true;
    step();
    assertTrue(m_rig.intake, "重新按下 LT 才会收球");
  }

  @Test
  void controllerLayoutTriggerOnlyUsesTheSelectedLayout() {
    EventLoop loop = new EventLoop();
    m_scheduler.setActiveButtonLoop(loop);
    Trigger xbox = button(() -> m_driver.x, loop);
    Trigger ps4 = button(() -> m_driver.y, loop);
    Trigger selected = RobotContainer.layoutTrigger(() -> m_driver.ps4Layout, xbox, ps4);

    m_driver.x = true;
    step();
    assertTrue(selected.getAsBoolean(), "Xbox 模式下应读取 Xbox 按键");

    m_driver.x = false;
    m_driver.ps4Layout = true;
    step();
    assertFalse(selected.getAsBoolean(), "PS4 模式下应屏蔽 Xbox 按键");

    m_driver.y = true;
    step();
    assertTrue(selected.getAsBoolean(), "PS4 模式下应读取 PS4 按键");

    m_driver.y = false;
    m_driver.ps4Layout = false;
    step();
    assertFalse(selected.getAsBoolean(), "切回 Xbox 后应屏蔽 PS4 按键");
  }

  /** 跑一个调度器周期（20ms 一拍）。 */
  private void step() {
    m_scheduler.run();
  }

  private static Trigger button(BooleanSupplier condition, EventLoop loop) {
    return new Trigger(loop, condition);
  }
}
