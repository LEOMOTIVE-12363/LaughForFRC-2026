package frc.robot;

import edu.wpi.first.net.WebServer;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.auto.StopLatch;

/**
 * 机器人生命周期入口。
 *
 * <p>只有一件事必须记住：{@link CommandScheduler#run()} 要每 20ms 调一次，
 * 否则所有命令都不会执行。
 */
public class Robot extends TimedRobot {

  private final RobotContainer m_robotContainer = new RobotContainer();
  private final StopLatch m_autoStop = new StopLatch();
  private final StopLatch m_eStop = new StopLatch();
  private Command m_autonomousCommand;

  @Override
  public void robotPeriodic() {
    if (m_eStop.update(m_robotContainer.isEStopRequested())) {
      CommandScheduler.getInstance().cancelAll();
      m_autonomousCommand = null;
      m_robotContainer.stopOutputs();
      return;
    }
    CommandScheduler.getInstance().run();
    if (isAutonomous() && m_autoStop.update(m_robotContainer.isAStopRequested())) {
      if (m_autonomousCommand != null) {
        m_autonomousCommand.cancel();
        m_autonomousCommand = null;
      }
      // 放在调度器之后，防止默认驾驶命令在同一周期重新写非零输出。
      m_robotContainer.stopOutputs();
    }
  }

  @Override
  public void robotInit() {
    // 让 Elastic 能通过 "Load Layout From Robot" (Ctrl+D) 拉取 deploy 里的布局文件。
    // 布局文件放在 src/main/deploy/elastic-layout-1219.json，改布局不用重新编译。
    WebServer.start(5800, Filesystem.getDeployDirectory().getPath());
  }

  @Override
  public void autonomousInit() {
    m_robotContainer.onAutoInit();
    boolean aStop = m_robotContainer.isAStopRequested();
    boolean eStop = m_robotContainer.isEStopRequested();
    m_autoStop.reset(aStop);
    m_eStop.reset(eStop);
    m_autonomousCommand = aStop || eStop ? null : m_robotContainer.getAutonomousCommand();
    if (m_autonomousCommand != null) {
      // Command.schedule() 已弃用，统一走 scheduler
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
    m_eStop.reset(m_robotContainer.isEStopRequested());
    m_robotContainer.onTeleopInit();
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void disabledInit() {
    m_eStop.reset(m_robotContainer.isEStopRequested());
    m_robotContainer.onDisabled();
  }

  @Override
  public void disabledPeriodic() {
    // E-Stop 只有在 disabled 时清掉按钮才复位，避免使能中误触恢复输出。
    m_eStop.reset(m_robotContainer.isEStopRequested());
  }

  @Override
  public void testInit() {
    m_eStop.reset(m_robotContainer.isEStopRequested());
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {}
}
