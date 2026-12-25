package frc.robot;

import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.button.CommandPS4Controller;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.auto.PathRecorder;
import frc.robot.auto.TrenchAutoPlan;
import frc.robot.commands.AutoRoutines;
import frc.robot.dashboard.DebugDashboard;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.DumperSubsystem;
import java.util.function.BooleanSupplier;

/**
 * 装配所有子系统 + 绑定按键。
 *
 * <p>这是全队最常改的文件，但应该"只做装配"：真正的逻辑放在 Subsystem 里。
 */
public class RobotContainer {

  private final DriveSubsystem m_drive = new DriveSubsystem();
  private final DumperSubsystem m_dumper = new DumperSubsystem();
  private final SendableChooser<AutoRoutines.DriveDirection> m_autoDirectionChooser =
      new SendableChooser<>();
  private final AutoRoutines m_autoRoutines =
      new AutoRoutines(m_drive, m_dumper, m_autoDirectionChooser::getSelected);
  private final PathRecorder m_recorder = new PathRecorder(m_drive, m_dumper);

  /** 只负责往 Elastic 发数据，没有命令，不需要接线。 */
  private final DebugDashboard m_dashboard = new DebugDashboard(m_drive, m_dumper, m_recorder);

  private enum ControllerLayout {
    XBOX,
    PS4
  }

  private static final double kTriggerThreshold = 0.5;

  private final CommandXboxController m_xbox = new CommandXboxController(0);
  private final CommandPS4Controller m_ps4 = new CommandPS4Controller(0);
  private final SendableChooser<ControllerLayout> m_controllerLayoutChooser =
      new SendableChooser<>();
  private final NetworkTableEntry m_controllerLayoutSelectionEntry =
      NetworkTableInstance.getDefault().getEntry("/SmartDashboard/Controller Layout/selected");

  private final SendableChooser<Command> m_autoChooser = new SendableChooser<>();

  public RobotContainer() {
    configureControllerLayout();
    configureDefaultCommands();
    configureBindings();
    configureAutoDirectionChooser();
    configureAutoChooser();
  }

  /** T3 Pro 可在 XInput / DS4 间切换；布局选择持久化，重启用上次的布局。 */
  private void configureControllerLayout() {
    m_controllerLayoutChooser.setDefaultOption("XInput", ControllerLayout.XBOX);
    m_controllerLayoutChooser.addOption("DS4", ControllerLayout.PS4);
    SmartDashboard.putData("Controller Layout", m_controllerLayoutChooser);
    m_controllerLayoutSelectionEntry.setDefaultString("XInput");
    m_controllerLayoutSelectionEntry.setPersistent();
  }

  private boolean isPs4Selected() {
    return m_controllerLayoutChooser.getSelected() == ControllerLayout.PS4;
  }

  /** 两个布局的触发器随时跟随选择器切换，非当前布局不会误触发。 */
  static Trigger layoutTrigger(BooleanSupplier ps4Selected, Trigger xbox, Trigger ps4) {
    return xbox.and(() -> !ps4Selected.getAsBoolean()).or(ps4.and(ps4Selected));
  }

  /**
   * 默认驾驶命令：只有 teleop 才写手柄驾驶输出，其他模式（自动、disabled 等）每周期停底盘。
   *
   * <p>堵住自动阶段默认驾驶命令泄漏手柄输入的洞；自动命令占用底盘时默认命令照常被打断，
   * 不受影响。ignoringDisable(true) 保证 disabled 时命令照常执行——此时只会走停底盘分支。
   * 生产与测试复用这一个工厂，测试里的调度语义就是生产语义。
   */
  static Command teleopOnlyDriveCommand(
      BooleanSupplier teleopActive, Runnable drive, Runnable stop, Subsystem driveSubsystem) {
    return Commands.run(
            () -> {
              if (teleopActive.getAsBoolean()) {
                drive.run();
              } else {
                stop.run();
              }
            },
            driveSubsystem)
        .ignoringDisable(true);
  }

  private void configureDefaultCommands() {
    // 左摇杆 Y 前后，右摇杆 X 转向。手柄往前推是负数，所以取反。
    // 默认驾驶只在 teleop 写非零输出；其他模式每周期停底盘（自动命令占用底盘时不受影响）。
    m_drive.setDefaultCommand(
        teleopOnlyDriveCommand(
            DriverStation::isTeleopEnabled,
            () ->
                m_drive.arcadeDrive(
                    isPs4Selected() ? -m_ps4.getLeftY() : -m_xbox.getLeftY(),
                    isPs4Selected() ? -m_ps4.getRightX() : -m_xbox.getRightX()),
            m_drive::stop,
            m_drive));
  }

  private void configureBindings() {
    // 发射、往回发射、吐球按住的时候收球让路；松开就自动恢复收球，不用重按 LT / L2
    Trigger shooting =
        layoutTrigger(
            this::isPs4Selected,
            m_xbox.rightTrigger(),
            new Trigger(() -> m_ps4.getR2Axis() > kTriggerThreshold));
    Trigger ejecting = layoutTrigger(this::isPs4Selected, m_xbox.rightBumper(), m_ps4.R1());
    Trigger unjamming = layoutTrigger(this::isPs4Selected, m_xbox.y(), m_ps4.triangle());

    // ---- 收球：按住左扳机 ----
    intakeTrigger(
            layoutTrigger(
                this::isPs4Selected,
                m_xbox.leftTrigger(),
                new Trigger(() -> m_ps4.getL2Axis() > kTriggerThreshold)),
            shooting,
            ejecting,
            unjamming)
        .whileTrue(m_dumper.intakeCommand());

    // ---- 发射：按住右扳机（先加速，到速自动送球）----
    shooting.whileTrue(m_dumper.shootCommand());

    // ---- 预起速：按一下 X / Square 开启，再按一下关闭（B / Circle 也能一起停）----
    layoutTrigger(this::isPs4Selected, m_xbox.x(), m_ps4.square())
        .onTrue(m_dumper.togglePreSpinCommand());

    // ---- 往回发射：按住右肩键（飞轮 kEjectRps，同样等到速才送球）----
    ejecting.whileTrue(m_dumper.ejectCommand());

    // ---- 换头：按一下左肩键，驾驶方向翻转（再按一下翻回来）----
    layoutTrigger(this::isPs4Selected, m_xbox.leftBumper(), m_ps4.L1())
        .onTrue(m_drive.toggleDriveDirectionCommand());

    // ---- 吐球：按住 Y / Triangle，intake + feed 反转；松手后停 intake + feed，预起速不变 ----
    unjamming.whileTrue(m_dumper.unjamCommand());

    // ---- 一键全停 ----
    layoutTrigger(this::isPs4Selected, m_xbox.b(), m_ps4.circle()).onTrue(m_dumper.stopCommand());

    // ---- 录路径：十字键 ←/↑/→ 选第 1/2/3 条自动；↓ 开始/结束录制 ----
    m_xbox.povLeft().onTrue(Commands.runOnce(() -> m_recorder.selectSlot(1)));
    m_xbox.povUp().onTrue(Commands.runOnce(() -> m_recorder.selectSlot(2)));
    m_xbox.povRight().onTrue(Commands.runOnce(() -> m_recorder.selectSlot(3)));
    m_xbox.povDown().onTrue(Commands.runOnce(m_recorder::toggle));

    // ---- 备用：用 A / Cross 做半自动"收球 -> 停"。调试期间很好用。 ----
    layoutTrigger(this::isPs4Selected, m_xbox.a(), m_ps4.cross())
        .onTrue(
            Commands.sequence(
                Commands.runOnce(m_dumper::startIntake, m_dumper),
                Commands.waitSeconds(0.4),
                Commands.runOnce(m_dumper::stopIntake, m_dumper)));
  }

  /**
   * 收球的触发条件：按住 LT / L2，并且没在发射 / 往回发射 / 吐球。
   *
   * <p>收球给那三个按键让路：它们一松开、条件重新成立，收球就自动恢复，不用重按 LT；
   * 发射按住时按下 LT 也不会插进来打断发射。这层让路关系由 {@code RobotContainerTest} 覆盖。
   */
  static Trigger intakeTrigger(
      Trigger leftTrigger, Trigger shooting, Trigger ejecting, Trigger unjamming) {
    return leftTrigger.and(shooting.negate()).and(ejecting.negate()).and(unjamming.negate());
  }

  /** 自动直线行驶方向，默认后退；Forward / Backward 会显示在 Elastic 下拉框里。 */
  private void configureAutoDirectionChooser() {
    m_autoDirectionChooser.setDefaultOption("Backward", AutoRoutines.DriveDirection.BACKWARD);
    m_autoDirectionChooser.addOption("Forward", AutoRoutines.DriveDirection.FORWARD);
    SmartDashboard.putData("Auto Drive Direction", m_autoDirectionChooser);
  }

  /**
   * 自动程序选择器。
   *
   * <p>在 Elastic 里会显示成 "Auto Selector" 下拉框，比赛时选一个就行。
   *
   * <p>发到 SmartDashboard 这张表上 Elastic 才认：它的 ComboBox Chooser 读的是
   * {@code /SmartDashboard/Auto Selector}。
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

    // Trench 出去吸球 → 同侧 Bump / Trench 回来 → 过线后 shooter 对准 Hub 发射（左右可选）
    for (TrenchAutoPlan.ReturnPath returnPath : TrenchAutoPlan.ReturnPath.values()) {
      for (TrenchAutoPlan.Side side : TrenchAutoPlan.Side.values()) {
        m_autoChooser.addOption(
            TrenchAutoPlan.optionName(side, returnPath),
            m_autoRoutines.trenchCollectAndShoot(side, returnPath));
      }
    }
    SmartDashboard.putData("Auto Selector", m_autoChooser);
  }

  /** 自动阶段入口。 */
  public Command getAutonomousCommand() {
    return m_autoChooser.getSelected();
  }

  public boolean isAStopRequested() {
    return m_dashboard.isAStopRequested();
  }

  public boolean isEStopRequested() {
    return m_dashboard.isEStopRequested();
  }

  /** 停止底盘与全部机构输出。 */
  public void stopOutputs() {
    m_dumper.stopAll();
    m_drive.stop();
  }

  /** 自动开始时清状态，避免测试模式留下的输出。 */
  public void onAutoInit() {
    stopOutputs();
  }

  /** teleop 开始时清状态，避免上一局残留的输出。 */
  public void onTeleopInit() {
    m_drive.resetDriveDirection();
    stopOutputs();
  }

  /** 机器人一 disable 就停机构，安全第一。 */
  public void onDisabled() {
    stopOutputs();
  }
}
