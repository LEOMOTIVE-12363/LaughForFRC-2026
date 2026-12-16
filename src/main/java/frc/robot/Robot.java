package frc.robot;

import edu.wpi.first.net.WebServer;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * 机器人生命周期入口。
 *
 * <p>只有一件事必须记住：{@link CommandScheduler#run()} 要每 20ms 调一次，
 * 否则所有命令都不会执行。
 */
public class Robot extends TimedRobot {

  private final RobotContainer m_robotContainer = new RobotContainer();
  private Command m_autonomousCommand;

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  @Override
  public void robotInit() {
    // 让 Elastic 能通过 "Load Layout From Robot" (Ctrl+D) 拉取 deploy 里的布局文件。
    // 布局文件放在 src/main/deploy/elastic-layout.json，改布局不用重新编译。
    WebServer.start(5800, Filesystem.getDeployDirectory().getPath());
  }

  @Override
  public void autonomousInit() {
    m_robotContainer.onAutoInit();
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();
    if (m_autonomousCommand != null) {
      // 2026 起 Command.schedule() 已弃用，统一走 scheduler
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopInit() {
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
    m_robotContainer.onTeleopInit();
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void disabledInit() {
    m_robotContainer.onDisabled();
  }

  @Override
  public void disabledPeriodic() {}

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {}
}
