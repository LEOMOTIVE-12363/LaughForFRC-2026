package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.wpilibj.event.EventLoop;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * 「收球让路」的按键组合（{@link RobotContainer#intakeTrigger}）与默认驾驶的 teleop 门控。
 *
 * <p>不碰硬件：手柄是几个可改的布尔值，机构只记下哪些动作正在跑。调度器和触发器用真的
 * WPILib 实现，所以测到的是按键绑定的真实行为——边沿触发、打断、松手后恢复。
 * 桌面上没有 Driver Station，机器人算 disabled：默认驾驶命令的 ignoringDisable 由
 * {@link RobotContainer#teleopOnlyDriveCommand} 自带（和生产完全一致），测试里的假自动
 * 命令仍要自己加 ignoringDisable 才跑得起来。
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

  /** 假底盘：记录每周期收到的是"写驾驶输出"还是"停"。 */
  private static final class FakeDrive {
    boolean drove;
    boolean stopped;
    double forward;
    double turn;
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

  @Test
  void emergencyStopHaltsDriveAndDumperAndRequestsTheSoftwareLatch() {
    Subsystem drive = new Subsystem() {};
    Subsystem dumper = new Subsystem() {};
    boolean[] driveRunning = {false};
    boolean[] dumperRunning = {false};
    boolean[] stoppedDrive = {false};
    boolean[] stoppedDumper = {false};
    boolean[] requestedLatch = {false};

    m_scheduler.schedule(
        Commands.run(() -> driveRunning[0] = true, drive)
            .finallyDo(() -> driveRunning[0] = false)
            .ignoringDisable(true));
    m_scheduler.schedule(
        Commands.run(() -> dumperRunning[0] = true, dumper)
            .finallyDo(() -> dumperRunning[0] = false)
            .ignoringDisable(true));
    step();
    assertTrue(driveRunning[0], "测试前底盘命令应该在运行");
    assertTrue(dumperRunning[0], "测试前机构命令应该在运行");

    Command stop =
        RobotContainer.emergencyStopCommand(
                () -> requestedLatch[0] = true,
                () -> stoppedDrive[0] = true,
                () -> stoppedDumper[0] = true,
                drive,
                dumper)
            .ignoringDisable(true);
    m_scheduler.schedule(stop);
    step();

    assertTrue(requestedLatch[0], "B 键必须请求锁存式软件 E-Stop");
    assertTrue(stoppedDrive[0], "B 键必须立即停底盘输出");
    assertTrue(stoppedDumper[0], "B 键必须立即停全部机构");
    assertFalse(driveRunning[0], "B 键必须取消正在跑的底盘命令");
    assertFalse(dumperRunning[0], "B 键必须取消正在跑的机构命令");
  }

  /**
   * 默认驾驶只在 teleop 写手柄输出；其他模式（自动、disabled 等）每周期停底盘。
   *
   * <p>直接用生产命令工厂 {@link RobotContainer#teleopOnlyDriveCommand}（含 ignoringDisable，
   * 和生产装配同一条路径），自动命令占用底盘时默认命令照常被打断。桌面 JVM 恒为 disabled，
   * 所以整个测试同时锁定了「disabled 下默认命令也每周期执行停底盘」的调度语义。
   */
  @Test
  void defaultDriveOnlyWritesOutputInTeleop() {
    FakeDrive drive = new FakeDrive();
    boolean[] teleopActive = {false};
    Subsystem driveSubsystem = new Subsystem() {};

    driveSubsystem.setDefaultCommand(
        RobotContainer.teleopOnlyDriveCommand(
            () -> teleopActive[0],
            () -> {
              drive.drove = true;
              drive.forward = 0.7;
              drive.turn = 0.3;
            },
            () -> drive.stopped = true,
            driveSubsystem));

    // 非 teleop：手柄值再大也不能写驾驶输出，每周期只停底盘
    // （第一拍调度器在周期末尾才把默认命令排进来，第二拍开始执行）
    step();
    step();
    assertFalse(drive.drove, "非 teleop 阶段默认驾驶不能写非零输出");
    assertTrue(drive.stopped, "非 teleop 阶段默认驾驶应该每周期停底盘");

    // 自动命令占用底盘时默认驾驶被打断：既不写驾驶输出，也不停底盘
    drive.stopped = false;
    Command autoCommand = Commands.run(() -> {}, driveSubsystem).ignoringDisable(true);
    m_scheduler.schedule(autoCommand);
    step();
    assertFalse(drive.drove, "自动命令占用底盘时默认驾驶应该被打断");
    assertFalse(drive.stopped, "自动命令占用底盘时默认驾驶不执行");

    // 自动命令结束，默认驾驶恢复；非 teleop 继续只停不写
    // （同样：下一拍末尾重新排进默认命令，再下一拍才执行）
    autoCommand.cancel();
    step();
    step();
    assertFalse(drive.drove, "自动命令结束后默认驾驶仍不能写输出");
    assertTrue(drive.stopped, "自动命令结束后默认驾驶恢复每周期停底盘");

    // teleop：恢复手柄驾驶
    drive.stopped = false;
    teleopActive[0] = true;
    step();
    assertTrue(drive.drove, "teleop 阶段默认驾驶应该写手柄输出");
    assertEquals(0.7, drive.forward, 0.0, "teleop 阶段写出正确的前进值");
    assertEquals(0.3, drive.turn, 0.0, "teleop 阶段写出正确的转向值");
    assertFalse(drive.stopped, "teleop 阶段默认驾驶不该停底盘");

    // 离开 teleop：立即回到只停不写
    drive.drove = false;
    teleopActive[0] = false;
    step();
    assertFalse(drive.drove, "离开 teleop 后默认驾驶不能再写输出");
    assertTrue(drive.stopped, "离开 teleop 后默认驾驶恢复每周期停底盘");
  }

  /** 跑一个调度器周期（20ms 一拍）。 */
  private void step() {
    m_scheduler.run();
  }

  private static Trigger button(BooleanSupplier condition, EventLoop loop) {
    return new Trigger(loop, condition);
  }
}
