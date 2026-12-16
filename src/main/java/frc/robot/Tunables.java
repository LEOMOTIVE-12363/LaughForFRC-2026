package frc.robot;

/**
 * 可以在 Elastic 面板上实时改的参数。
 *
 * <p>仪表盘每 20ms 把 NetworkTables 上的值抄回来，子系统读这里而不是直接读
 * {@link Constants}。所以改完立刻生效，不用重新部署。
 *
 * <p>重启机器人后会回到 {@link Constants} 里的默认值——面板上的改动不会保存，
 * 调好之后记得把数值抄回 {@code Constants.java} 提交。
 */
public final class Tunables {
  private Tunables() {}

  /** 正常发射的飞轮目标转速（rps）。 */
  public static double shooterRps = Constants.Dumper.kShooterRps;

  /** 怠速：预起速、打完一发之后的空转转速（rps）。 */
  public static double preSpinRps = Constants.Dumper.kPreSpinRps;

  /** 往回发射的飞轮目标转速（rps）。 */
  public static double ejectRps = Constants.Dumper.kEjectRps;

  /** 发射时 feed 的出力（0~1）。 */
  public static double feedDuty = Constants.Dumper.kFeedDuty;

  /** 收球时 intake 的出力（0~1）。 */
  public static double intakeDuty = Constants.Dumper.kIntakeDuty;
}
