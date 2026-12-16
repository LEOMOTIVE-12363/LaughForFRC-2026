package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

/**
 * 程序入口。不要在这里写逻辑，也不要改这个文件。
 *
 * <p>仿真运行时：{@code ./gradlew simulateJava}
 */
public final class Main {
  private Main() {}

  public static void main(String... args) {
    RobotBase.startRobot(Robot::new);
  }
}
