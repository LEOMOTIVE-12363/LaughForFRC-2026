package frc.robot.dashboard;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import edu.wpi.first.networktables.BooleanEntry;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import java.io.IOException;
import java.net.ServerSocket;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * 面板上的持久化设置（手动 / 自动转速、反卡球、自动距离）真的能跨"机器人程序重启"保留。
 *
 * <p>桌面上没有 roboRIO，就在同一个进程里起真的 NetworkTables 服务器来扮演机器人那一侧：
 * 它的存盘文件相当于 roboRIO 上的 networktables.json；再起一个客户端扮演 Elastic 面板。
 * "重启"= 把服务器停掉、用同一个存盘文件再起一个，然后像 {@link DebugDashboard} 那样重建参数。
 *
 * <p>跑完这几个测试，控制台会出现几行 {@code NT: NT4 socket error: operation canceled}：那是 NT 的
 * 原生库在测试收尾断开连接时打的，无害，也不是构建出错。
 */
class DebugDashboardPersistenceTest {

  private static final String kNormalRps = "Shooter/Setpoint/NormalRps";
  private static final String kAntiJam = "Shooter/AntiJam";
  private static final double kDefaultRps = 65.0;

  /** 每个测试一份新的存盘目录，互不串台。 */
  @TempDir Path m_tempDir;

  private final List<NetworkTableInstance> m_instances = new ArrayList<>();

  @AfterEach
  void shutEverythingDown() {
    for (NetworkTableInstance inst : m_instances) {
      inst.stopClient();
      inst.stopServer();
      inst.close();
    }
    m_instances.clear();
  }

  @Test
  void settingsSurviveARobotProgramRestart() throws IOException {
    Path persistFile = m_tempDir.resolve("networktables.json");
    Ports ports = freePorts();

    // 第一次开机：还没存过任何值，用的是代码里的默认值
    NetworkTableInstance robot = startRobot(persistFile, ports);
    DoubleEntry target = DebugDashboard.persistentDoubleEntry(robot, kNormalRps, kDefaultRps);
    BooleanEntry antiJam = DebugDashboard.persistentBooleanEntry(robot, kAntiJam, false);
    NetworkTableInstance dashboard = startDashboard(ports);
    await(dashboard::isConnected, "面板应该连上机器人");
    assertEquals(kDefaultRps, target.get());
    assertFalse(antiJam.get());
    assertTrue(target.getTopic().isPersistent(), "目标转速要标成 persistent");
    assertTrue(antiJam.getTopic().isPersistent(), "反卡球开关要标成 persistent");

    // 在面板上各改一次
    dashboard.getDoubleTopic("/Dashboard/" + kNormalRps).publish().set(72.0);
    dashboard.getBooleanTopic("/Dashboard/" + kAntiJam).publish().set(true);
    awaitValue(target, 72.0, "机器人应该读到面板上的新值");
    awaitFlag(antiJam, true, "机器人应该读到反卡球开关的新值");
    awaitSaved(persistFile, "\"value\": 72.0", "服务器应该把新值存盘");

    // 机器人程序重启：服务器跟着关掉再起来，读的是同一个存盘文件
    dispose(dashboard);
    dispose(robot);
    robot = startRobot(persistFile, ports);

    target = DebugDashboard.persistentDoubleEntry(robot, kNormalRps, kDefaultRps);
    antiJam = DebugDashboard.persistentBooleanEntry(robot, kAntiJam, false);
    awaitValue(target, 72.0, "重启后应该还是面板上次的值，而不是代码里的默认值");
    awaitFlag(antiJam, true, "反卡球开关同样保留");
  }

  @Test
  void changeMadeRightBeforeShutdownIsNotSaved() throws IOException {
    // 服务器在值变化后约 1 秒才存盘，停服务器不会补存：改完立刻断电，这次改动就没了。
    // 这是 NetworkTables 的行为，写进 README 让用车的人知道；哪天它变了，这个测试会提醒
    Path persistFile = m_tempDir.resolve("networktables.json");
    Ports ports = freePorts();

    NetworkTableInstance robot = startRobot(persistFile, ports);
    DoubleEntry target = DebugDashboard.persistentDoubleEntry(robot, kNormalRps, kDefaultRps);
    NetworkTableInstance dashboard = startDashboard(ports);
    await(dashboard::isConnected, "面板应该连上机器人");
    dashboard.getDoubleTopic("/Dashboard/" + kNormalRps).publish().set(72.0);
    awaitValue(target, 72.0, "机器人应该读到面板上的新值");

    dispose(dashboard);
    dispose(robot);
    robot = startRobot(persistFile, ports);
    target = DebugDashboard.persistentDoubleEntry(robot, kNormalRps, kDefaultRps);

    assertEquals(kDefaultRps, target.get(), "改完不到 1 秒就重启，这次改动还没存盘");
  }

  @Test
  void freshRobotUsesTheCodeDefaults() throws IOException {
    NetworkTableInstance robot = startRobot(m_tempDir.resolve("networktables.json"), freePorts());

    DoubleEntry target = DebugDashboard.persistentDoubleEntry(robot, kNormalRps, kDefaultRps);
    BooleanEntry antiJam = DebugDashboard.persistentBooleanEntry(robot, kAntiJam, false);

    assertEquals(kDefaultRps, target.get(), "没存过值就用代码默认值");
    assertFalse(antiJam.get(), "反卡球默认关闭");
  }

  @Test
  void plainEntriesAreNotRestored() throws IOException {
    // 对照组：没标 persistent 的参数重启后不保留，说明上面那个测试靠的确实是持久化。
    // 同一个机器人上再放一个持久化的参数，用它判断"存盘已经发生"
    Path persistFile = m_tempDir.resolve("networktables.json");
    Ports ports = freePorts();

    NetworkTableInstance robot = startRobot(persistFile, ports);
    DoubleEntry plain = robot.getDoubleTopic("/Dashboard/" + kNormalRps).getEntry(kDefaultRps);
    BooleanEntry antiJam = DebugDashboard.persistentBooleanEntry(robot, kAntiJam, false);
    NetworkTableInstance dashboard = startDashboard(ports);
    await(dashboard::isConnected, "面板应该连上机器人");
    dashboard.getDoubleTopic("/Dashboard/" + kNormalRps).publish().set(72.0);
    dashboard.getBooleanTopic("/Dashboard/" + kAntiJam).publish().set(true);
    awaitValue(plain, 72.0, "机器人应该读到面板上的新值");
    awaitSaved(persistFile, "\"value\": true", "服务器应该把持久化参数存盘");

    dispose(dashboard);
    dispose(robot);
    robot = startRobot(persistFile, ports);
    plain = robot.getDoubleTopic("/Dashboard/" + kNormalRps).getEntry(kDefaultRps);
    antiJam = DebugDashboard.persistentBooleanEntry(robot, kAntiJam, false);

    awaitFlag(antiJam, true, "持久化的参数回来了，说明存盘和重启都真的发生了");
    assertEquals(kDefaultRps, plain.get(), "没标 persistent 的参数不保留");
  }

  @Test
  void outOfRangeValueIsClampedAndWrittenBackToTheDashboard() throws IOException {
    Path persistFile = m_tempDir.resolve("networktables.json");
    Ports ports = freePorts();

    NetworkTableInstance robot = startRobot(persistFile, ports);
    DoubleEntry target = DebugDashboard.persistentDoubleEntry(robot, kNormalRps, kDefaultRps);
    NetworkTableInstance dashboard = startDashboard(ports);
    await(dashboard::isConnected, "面板应该连上机器人");
    DoubleSubscriber panelView =
        dashboard.getDoubleTopic("/Dashboard/" + kNormalRps).subscribe(0.0);

    // 从面板上填了一个出界的值
    dashboard.getDoubleTopic("/Dashboard/" + kNormalRps).publish().set(150.0);
    awaitValue(target, 150.0, "机器人应该读到面板上的值");

    assertEquals(120.0, DebugDashboard.copyRps(target, kDefaultRps), "越界的值夹回滑条上限");
    await(() -> panelView.get() == 120.0, "夹回来的值要写回面板，滑条才会弹回");
    awaitSaved(persistFile, "\"value\": 120.0", "服务器应该把夹回来的值存盘");

    // 写回去的是合法值，重启后保留的也是它
    dispose(dashboard);
    dispose(robot);
    robot = startRobot(persistFile, ports);
    target = DebugDashboard.persistentDoubleEntry(robot, kNormalRps, kDefaultRps);
    awaitValue(target, 120.0, "重启后应该是夹回来的值");
  }

  @Test
  void autoSettingsSurviveARobotProgramRestart() throws IOException {
    Path persistFile = m_tempDir.resolve("networktables.json");
    Ports ports = freePorts();

    NetworkTableInstance robot = startRobot(persistFile, ports);
    var auto = DebugDashboard.publishAutoEntries(robot, 65.0, 1.8);
    NetworkTableInstance dashboard = startDashboard(ports);
    await(dashboard::isConnected, "面板应该连上机器人");

    assertEquals("/Dashboard/Auto/Setpoint/ShooterRps", auto.shooterRps().getTopic().getName());
    assertEquals(
        "/Dashboard/Auto/Setpoint/DriveDistanceMeters",
        auto.driveDistanceMeters().getTopic().getName());
    assertTrue(auto.shooterRps().getTopic().isPersistent());
    assertTrue(auto.driveDistanceMeters().getTopic().isPersistent());

    dashboard.getDoubleTopic("/Dashboard/Auto/Setpoint/ShooterRps").publish().set(80.0);
    dashboard.getDoubleTopic("/Dashboard/Auto/Setpoint/DriveDistanceMeters").publish().set(1.2);
    awaitValue(auto.shooterRps(), 80.0, "机器人应该读到自动转速");
    awaitValue(auto.driveDistanceMeters(), 1.2, "机器人应该读到自动距离");
    awaitSaved(persistFile, "\"value\": 80.0", "自动转速应该存盘");
    awaitSaved(persistFile, "\"value\": 1.2", "自动距离应该存盘");

    dispose(dashboard);
    dispose(robot);
    robot = startRobot(persistFile, ports);
    auto = DebugDashboard.publishAutoEntries(robot, 65.0, 1.8);

    awaitValue(auto.shooterRps(), 80.0, "重启后保留自动转速");
    awaitValue(auto.driveDistanceMeters(), 1.2, "重启后保留自动距离");
  }

  /** 机器人那一侧监听的端口：NT3 和 NT4 各一个，面板只连 NT4 那个。 */
  private record Ports(int nt3, int nt4) {}

  /** 起一个 NT 服务器，扮演 roboRIO 上机器人程序那一侧。 */
  private NetworkTableInstance startRobot(Path persistFile, Ports ports) {
    NetworkTableInstance robot = track(NetworkTableInstance.create());
    robot.startServer(persistFile.toString(), "127.0.0.1", ports.nt3(), ports.nt4());
    return robot;
  }

  /** 起一个客户端，扮演 Elastic 面板那一侧。 */
  private NetworkTableInstance startDashboard(Ports ports) {
    NetworkTableInstance dashboard = track(NetworkTableInstance.create());
    dashboard.startClient4("test-dashboard");
    dashboard.setServer("127.0.0.1", ports.nt4());
    return dashboard;
  }

  private NetworkTableInstance track(NetworkTableInstance inst) {
    m_instances.add(inst);
    return inst;
  }

  /** 关掉一个实例并从名单里划掉，免得 @AfterEach 再关一遍。 */
  private void dispose(NetworkTableInstance inst) {
    inst.stopClient();
    inst.stopServer();
    inst.close();
    m_instances.remove(inst);
  }

  /**
   * 两个空闲端口：一个给 NT3 监听、一个给 NT4 监听。服务器两个协议各监听一个端口，不能相同，
   * 所以两个套接字要同时开着再取号，否则系统可能把同一个号发两次。
   */
  private static Ports freePorts() throws IOException {
    try (ServerSocket nt3 = new ServerSocket(0);
        ServerSocket nt4 = new ServerSocket(0)) {
      return new Ports(nt3.getLocalPort(), nt4.getLocalPort());
    }
  }

  private static void awaitValue(DoubleEntry entry, double expected, String message) {
    await(() -> entry.get() == expected, message);
  }

  private static void awaitFlag(BooleanEntry entry, boolean expected, String message) {
    await(() -> entry.get() == expected, message);
  }

  /**
   * 等存盘文件里出现某段内容。
   *
   * <p>服务器在值变化后大约 1 秒才把持久化的值写盘，停服务器也不会补存，所以"重启"之前必须等它
   * 真的落盘——不然测到的是"改完 1 秒内断电会丢"那回事。
   */
  private static void awaitSaved(Path persistFile, String fragment, String message) {
    await(
        () -> {
          if (!Files.isRegularFile(persistFile)) {
            return false;
          }
          try {
            return Files.readString(persistFile).contains(fragment);
          } catch (IOException e) {
            return false;
          }
        },
        message);
  }

  /** 等一个条件成立；NT 是异步的，值要过一会儿才到。超过 5 秒还不成立就判失败。 */
  private static void await(BooleanSupplier condition, String message) {
    long deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(5);
    while (!condition.getAsBoolean()) {
      if (System.nanoTime() >= deadline) {
        fail(message);
      }
      try {
        Thread.sleep(20);
      } catch (InterruptedException e) {
        Thread.currentThread().interrupt();
        fail("等待被中断：" + message);
      }
    }
  }
}
