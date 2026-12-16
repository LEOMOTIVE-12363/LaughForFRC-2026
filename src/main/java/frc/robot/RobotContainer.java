package frc.robot;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.auto.PathRecorder;
import frc.robot.commands.AutoRoutines;
import frc.robot.dashboard.DebugDashboard;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.DumperSubsystem;

/**
 * 装配所有子系统 + 绑定按键。
 *
 * <p>这是全队最常改的文件，但应该"只做装配"：真正的逻辑放在 Subsystem 里。
 */
public class RobotContainer {

  private final DriveSubsystem m_drive = new DriveSubsystem();
  private final DumperSubsystem m_dumper = new DumperSubsystem();
  private final AutoRoutines m_autoRoutines = new AutoRoutines(m_drive, m_dumper);
  private final PathRecorder m_recorder = new PathRecorder(m_drive, m_dumper);

  /** 只负责往 Elastic 发数据，没有命令，不需要接线。 */
  private final DebugDashboard m_dashboard = new DebugDashboard(m_drive, m_dumper, m_recorder);

  private final CommandXboxController m_driver = new CommandXboxController(0);

  private final SendableChooser<Command> m_autoChooser = new SendableChooser<>();

  public RobotContainer() {
    configureDefaultCommands();
    configureBindings();
    configureAutoChooser();
  }

  private void configureDefaultCommands() {
    // 左摇杆 Y 前后，右摇杆 X 转向。手柄往前推是负数，所以取反。
    m_drive.setDefaultCommand(
        m_drive.arcadeDriveCommand(
            () -> -m_driver.getLeftY(),
            () -> m_driver.getRightX()));
  }

  private void configureBindings() {
    // ---- 收球：按住左扳机 ----
    m_driver.leftTrigger().whileTrue(m_dumper.intakeCommand());

    // ---- 发射：按住右扳机（先加速，到速自动送球）----
    m_driver.rightTrigger().whileTrue(m_dumper.shootCommand());

    // ---- 预起速：按一下 X 开启，再按一下关闭（B 键也能一起停）----
    m_driver.x().onTrue(m_dumper.togglePreSpinCommand());

    // ---- 往回发射：按住右肩键（飞轮 kEjectRps，同样等到速才送球）----
    m_driver.rightBumper().whileTrue(m_dumper.ejectCommand());

    // ---- 换头：按一下左肩键，驾驶方向翻转（再按一下翻回来）----
    m_driver.leftBumper().onTrue(m_drive.toggleDriveDirectionCommand());

    // ---- 吐球：按住 Y，intake + feed 反转 ----
    m_driver.y().whileTrue(m_dumper.unjamCommand());

    // ---- 一键全停 ----
    m_driver.b().onTrue(m_dumper.stopCommand());

    // ---- 录路径：十字键 ←/↑/→ 选第 1/2/3 条自动；↓ 开始/结束录制 ----
    m_driver.povLeft().onTrue(Commands.runOnce(() -> m_recorder.selectSlot(1)));
    m_driver.povUp().onTrue(Commands.runOnce(() -> m_recorder.selectSlot(2)));
    m_driver.povRight().onTrue(Commands.runOnce(() -> m_recorder.selectSlot(3)));
    m_driver.povDown().onTrue(Commands.runOnce(m_recorder::toggle));

    // ---- 备用：用 A 键做半自动"收球 -> 停"。调试期间很好用。 ----
    Trigger aButton = m_driver.a();
    aButton.onTrue(
        Commands.sequence(
            Commands.runOnce(m_dumper::startIntake, m_dumper),
            Commands.waitSeconds(0.4),
            Commands.runOnce(m_dumper::stopIntake, m_dumper)));
  }

  /**
   * 自动程序选择器。
   *
   * <p>在 Elastic 里会显示成 "Auto Selector" 下拉框，比赛时选一个就行。
   *
   * <p>注意：2026 起 SmartDashboard 已标记弃用，但 Elastic 仍然读这张表，
   * 所以现在这么发布是能用的；2027 换新控制台时再改成 NT4 主题即可。
   */
  private void configureAutoChooser() {
    m_autoChooser.setDefaultOption("None", m_autoRoutines.none());

    // 十字键选哪条，这里就跑哪条（自动开始时才读，所以改选后不用重进程序）
    m_autoChooser.addOption(
        "Recorded (D-pad)", m_autoRoutines.recordedPath(() -> m_recorder.getSlot()));

    m_autoChooser.addOption("Drive Test (2m / 90deg / 1m)", m_autoRoutines.driveTest());
    m_autoChooser.addOption("Shoot Only", m_autoRoutines.shootOnly());
    m_autoChooser.addOption("Drive + Shoot", m_autoRoutines.driveAndShoot());
    m_autoChooser.addOption("Drive + Intake", m_autoRoutines.driveAndIntake());
    SmartDashboard.putData("Auto Selector", m_autoChooser);
  }

  /** 自动阶段入口。 */
  public Command getAutonomousCommand() {
    return m_autoChooser.getSelected();
  }

  /** 自动开始时清状态，避免测试模式留下的输出。 */
  public void onAutoInit() {
    m_dumper.stopAll();
    m_drive.stop();
  }

  /** teleop 开始时清状态，避免上一局残留的输出。 */
  public void onTeleopInit() {
    m_drive.resetDriveDirection();
    m_dumper.stopAll();
    m_drive.stop();
  }

  /** 机器人一 disable 就停机构，安全第一。 */
  public void onDisabled() {
    m_dumper.stopAll();
    m_drive.stop();
  }
}
