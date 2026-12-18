package frc.robot;

/**
 * 可以在 Elastic 面板上实时改的参数。
 *
 * <p>仪表盘每 20ms 把 NetworkTables 上的值抄回来，子系统读这里而不是直接读
 * {@link Constants}。所以改完立刻生效，不用重新部署。
 *
 * <p>重启机器人后大部分会回到 {@link Constants} 里的默认值——面板上的改动不会保存，
 * 调好之后记得把数值抄回 {@code Constants.java} 提交。手动转速、反卡球、自动转速和自动距离
 * 这四项持久化，重启后保留上次的值。
 */
public final class Tunables {
  private Tunables() {}

  /** 正常发射的飞轮目标转速（rps）。持久化：重启后保留面板上次的值。 */
  public static double shooterRps = Constants.Dumper.kShooterRps;

  /** 怠速：预起速、打完一发之后的空转转速（rps）。 */
  public static double preSpinRps = Constants.Dumper.kPreSpinRps;

  /** 往回发射的飞轮目标转速（rps）。 */
  public static double ejectRps = Constants.Dumper.kEjectRps;

  /** 发射时 feed 的出力（0~1）。 */
  public static double feedDuty = Constants.Dumper.kFeedDuty;

  /** 收球时 intake 的出力（0~1）。 */
  public static double intakeDuty = Constants.Dumper.kIntakeDuty;

  /** 反卡球开关，持久化：打开后飞轮到速前 feed 反转、上过速后掉速就停喂。 */
  public static boolean antiJam = Constants.Dumper.kAntiJamDefault;

  /** 固定发射自动的飞轮目标转速（rps），与手动转速分开。持久化。 */
  public static double autoShooterRps = Constants.Dumper.kAutoShooterRps;

  /** 自动行驶距离（米），方向由 Auto Drive Direction 选择。持久化。 */
  public static double autoDriveDistanceMeters = Constants.Drive.kAutoDriveDefaultDistanceMeters;
}
