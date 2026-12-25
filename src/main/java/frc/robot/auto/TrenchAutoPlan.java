package frc.robot.auto;

import frc.robot.Constants;
import java.util.ArrayList;
import java.util.List;

/**
 * Trench 出去吸球、同侧 Bump / Trench 回来、过起始线后把车尾 shooter 对准 Hub 的纯几何路线规划。
 *
 * <p>不碰硬件：只根据 {@link Parameters} 生成相对运动步骤（直线距离、原地转角、边开边吸）和最后的
 * 瞄准转角，由 {@code AutoRoutines} 翻译成子系统命令。所有输出都是相对车身自身的距离与角度，所以
 * 左 / 右严格镜像，且红蓝通用（发车时 intake 朝 neutral zone、整车停在最外侧 Trench 口）。
 *
 * <p>方向契约：intake 在车头（{@code driveDistance} 正值的前进端），shooter 在车尾（与 intake 相差
 * 180°），固定 hood 无角度调节，所以最后靠原地转向把车尾 shooter 转到正对 Hub 参考点。
 */
public final class TrenchAutoPlan {

  /**
   * 左 / 右侧：以发车时 intake 朝 neutral zone 的车体左右为准。
   *
   * <p>LEFT = 左外侧 Trench（贴左边护栏一侧），RIGHT = 右外侧 Trench（贴右边护栏一侧）。
   */
  public enum Side {
    LEFT,
    RIGHT
  }

  /** 回联盟区走的路线：翻越同侧 Bump 回来，或从同侧 Trench 穿回来。 */
  public enum ReturnPath {
    BUMP,
    TRENCH
  }

  /** 单步动作类型。 */
  public enum StepKind {
    /** 直行（value 单位米，正 = 车头前进）。 */
    DRIVE,
    /** 原地转向（value 单位度，正 = 向右转，与 {@code turnInPlace} 一致）。 */
    TURN,
    /** 边开 intake 边直行（value 单位米，正 = 前进）。 */
    INTAKE_DRIVE
  }

  /** 一步相对动作。 */
  public record Step(StepKind kind, double value) {
    public Step {
      if (kind == null || !Double.isFinite(value)) {
        throw new IllegalArgumentException("非法自动步骤: " + kind + ", value=" + value);
      }
    }
  }

  /** 参考平面上的点（仅用于推导相对距离与瞄准角，不直接下发给机器人）。 */
  public record Point(double x, double y) {}

  /** 路线几何参数；比赛默认从 {@link Constants.AutoTrench} 读取。 */
  public record Parameters(
      Side side,
      ReturnPath returnPath,
      double fieldWidthMeters,
      double startingLineXMeters,
      double stripDepthMeters,
      double trenchCenterFromGuardrailMeters,
      double bumpCenterFromGuardrailMeters,
      double hubTargetXMeters,
      double robotHalfLengthMeters,
      double startBumperBehindLineMeters,
      double exitMarginMeters,
      double intakeNudgeTurnDeg,
      double intakeNudgeMeters,
      double intakeDistanceBumpReturnMeters,
      double intakeDistanceTrenchReturnMeters,
      double trenchReturnLaneOffsetMeters,
      double shootLineClearanceMeters) {

    public Parameters {
      if (side == null || returnPath == null) {
        throw new IllegalArgumentException("side / returnPath 不能为 null");
      }
      requirePositiveFinite(fieldWidthMeters, "fieldWidthMeters");
      requirePositiveFinite(startingLineXMeters, "startingLineXMeters");
      requirePositiveFinite(stripDepthMeters, "stripDepthMeters");
      requirePositiveFinite(trenchCenterFromGuardrailMeters, "trenchCenterFromGuardrailMeters");
      requirePositiveFinite(bumpCenterFromGuardrailMeters, "bumpCenterFromGuardrailMeters");
      requirePositiveFinite(hubTargetXMeters, "hubTargetXMeters");
      requirePositiveFinite(robotHalfLengthMeters, "robotHalfLengthMeters");
      if (!Double.isFinite(startBumperBehindLineMeters) || startBumperBehindLineMeters < 0.0) {
        throw new IllegalArgumentException("startBumperBehindLineMeters 必须 >= 0");
      }
      requirePositiveFinite(exitMarginMeters, "exitMarginMeters");
      if (!Double.isFinite(intakeNudgeTurnDeg)
          || intakeNudgeTurnDeg <= 0.0
          || intakeNudgeTurnDeg >= 90.0) {
        throw new IllegalArgumentException("intakeNudgeTurnDeg 必须在 0~90 度之间");
      }
      requirePositiveFinite(intakeNudgeMeters, "intakeNudgeMeters");
      requirePositiveFinite(intakeDistanceBumpReturnMeters, "intakeDistanceBumpReturnMeters");
      requirePositiveFinite(intakeDistanceTrenchReturnMeters, "intakeDistanceTrenchReturnMeters");
      if (!Double.isFinite(trenchReturnLaneOffsetMeters) || trenchReturnLaneOffsetMeters < 0.0) {
        throw new IllegalArgumentException("trenchReturnLaneOffsetMeters 必须 >= 0");
      }
      requirePositiveFinite(shootLineClearanceMeters, "shootLineClearanceMeters");
    }

    /** 从 {@link Constants.AutoTrench} 读取当前默认参数。 */
    public static Parameters fromConstants(Side side, ReturnPath returnPath) {
      return new Parameters(
          side,
          returnPath,
          Constants.AutoTrench.kFieldWidthMeters,
          Constants.AutoTrench.kStartingLineXMeters,
          Constants.AutoTrench.kStripDepthMeters,
          Constants.AutoTrench.kTrenchCenterFromGuardrailMeters,
          Constants.AutoTrench.kBumpCenterFromGuardrailMeters,
          Constants.AutoTrench.kHubTargetXMeters,
          Constants.AutoTrench.kRobotHalfLengthMeters,
          Constants.AutoTrench.kStartBumperBehindLineMeters,
          Constants.AutoTrench.kExitMarginMeters,
          Constants.AutoTrench.kIntakeNudgeTurnDeg,
          Constants.AutoTrench.kIntakeNudgeMeters,
          Constants.AutoTrench.kIntakeDistanceBumpReturnMeters,
          Constants.AutoTrench.kIntakeDistanceTrenchReturnMeters,
          Constants.AutoTrench.kTrenchReturnLaneOffsetMeters,
          Constants.AutoTrench.kShootLineClearanceMeters);
    }

    /** Hub 顶部开口水平参考点的横向 Y：Hub 在场地宽度方向居中。 */
    public double hubTargetYMeters() {
      return fieldWidthMeters / 2.0;
    }
  }

  private final Parameters m_params;
  private final List<Step> m_driveSteps;
  private final double m_aimTurnDegrees;
  private final Point m_startCenterBlueFrame;

  public TrenchAutoPlan(Parameters params) {
    m_params = params;
    double s = params.side() == Side.LEFT ? 1.0 : -1.0;

    double trenchY =
        params.side() == Side.LEFT
            ? params.fieldWidthMeters() - params.trenchCenterFromGuardrailMeters()
            : params.trenchCenterFromGuardrailMeters();
    double xStart =
        params.startingLineXMeters()
            - params.robotHalfLengthMeters()
            - params.startBumperBehindLineMeters();
    m_startCenterBlueFrame = new Point(xStart, trenchY);

    double stripFarX = params.startingLineXMeters() + params.stripDepthMeters();
    double x1 = stripFarX + params.robotHalfLengthMeters() + params.exitMarginMeters();
    double xShoot =
        params.startingLineXMeters()
            - params.robotHalfLengthMeters()
            - params.shootLineClearanceMeters();

    List<Step> steps = new ArrayList<>();

    // 1. 直行穿过所选外侧 Trench 进入 neutral zone，整车（含车尾）离开障碍带远边
    double driveOut = x1 - xStart;
    requirePositiveLeg(driveOut, "出 Trench 直行");
    steps.add(new Step(StepKind.DRIVE, driveOut));

    // 2. 先小角度朝场心转 -> 边吸边走一小段远离护栏 -> 补转剩下的角度，凑成朝场心的 90°
    addTurn(steps, params.intakeNudgeTurnDeg() * s);
    steps.add(new Step(StepKind.INTAKE_DRIVE, params.intakeNudgeMeters()));
    addTurn(steps, (90.0 - params.intakeNudgeTurnDeg()) * s);

    double nudgeInwardMeters =
        params.intakeNudgeMeters() * Math.sin(Math.toRadians(params.intakeNudgeTurnDeg()));
    double xAfterTurn1 =
        x1
            + params.intakeNudgeMeters()
                * Math.cos(Math.toRadians(params.intakeNudgeTurnDeg()));

    // 3. 主吸球横移段：边开 intake 边往场心扫到目标横向位置
    double totalInward =
        params.returnPath() == ReturnPath.BUMP
            ? params.intakeDistanceBumpReturnMeters()
            : params.intakeDistanceTrenchReturnMeters();
    double mainIntakeDrive = totalInward - nudgeInwardMeters;
    requirePositiveLeg(mainIntakeDrive, "吸球横移");
    steps.add(new Step(StepKind.INTAKE_DRIVE, mainIntakeDrive));

    // 4. 对准回场方向并从同侧 Bump 或 Trench 回到联盟区起始线以内
    double yShoot;
    if (params.returnPath() == ReturnPath.BUMP) {
      // 当前车头朝场心：左侧再右转 90°、右侧镜像左转 90°，车头朝 -X（车尾 shooter 朝 +X）
      addTurn(steps, 90.0 * s);
      yShoot = trenchY - s * totalInward;
    } else {
      // 先转 180° 面朝外侧 Trench 方向，横退回离 Trench 中心线 laneOffset 的位置，
      // 再转 90° 让车头正对 -X 直穿 Trench；位置与角度都不在贴护栏的 Trench 中心上做多余摆动
      addTurn(steps, 180.0 * s);
      double outwardDrive = totalInward - params.trenchReturnLaneOffsetMeters();
      requirePositiveLeg(outwardDrive, "退回 Trench 走廊");
      steps.add(new Step(StepKind.DRIVE, outwardDrive));
      addTurn(steps, -90.0 * s);
      yShoot = trenchY - s * params.trenchReturnLaneOffsetMeters();
    }

    double returnDrive = xAfterTurn1 - xShoot;
    requirePositiveLeg(returnDrive, "回联盟区直行");
    steps.add(new Step(StepKind.DRIVE, returnDrive));
    m_driveSteps = List.copyOf(steps);

    // 5. 最后原地瞄准：此时车头朝 -X、车尾 shooter 朝 +X；把车尾转到正对 Hub 参考点
    double desiredShooterBearingDeg =
        Math.toDegrees(
            Math.atan2(params.hubTargetYMeters() - yShoot, params.hubTargetXMeters() - xShoot));
    // turnInPlace(deg) 使车头角与车尾 shooter 角都变化 -deg，当前 shooter 朝 +X（0°）
    m_aimTurnDegrees = normalizeDegrees(-desiredShooterBearingDeg);
  }

  private static void addTurn(List<Step> steps, double degrees) {
    if (degrees != 0.0) {
      steps.add(new Step(StepKind.TURN, degrees));
    }
  }

  private static void requirePositiveLeg(double meters, String name) {
    if (!Double.isFinite(meters) || meters <= 0.0) {
      throw new IllegalArgumentException(name + "推导出的行驶距离必须 > 0，当前为 " + meters);
    }
  }

  private static void requirePositiveFinite(double value, String name) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(name + " 必须是有限正数，当前为 " + value);
    }
  }

  private static double normalizeDegrees(double degrees) {
    double wrapped = (degrees + 180.0) % 360.0;
    if (wrapped < 0.0) {
      wrapped += 360.0;
    }
    return wrapped - 180.0;
  }

  /** Elastic {@code Auto Selector} 里显示的选项名（外部接口，改名要同步 README）。 */
  public static String optionName(Side side, ReturnPath returnPath) {
    if (side == null || returnPath == null) {
      throw new IllegalArgumentException("side / returnPath 不能为 null");
    }
    String base =
        switch (returnPath) {
          case BUMP -> "Trench-Bump";
          case TRENCH -> "Trench-Trench";
        };
    return base + (side == Side.LEFT ? " Left" : " Right");
  }

  public Parameters parameters() {
    return m_params;
  }

  /**
   * 发车时车中心在蓝方参考系的参考位置。
   *
   * <p>参考系 X 从本 Alliance Wall 指向 neutral zone，Y 朝驾驶员左手边。
   */
  public Point startCenterBlueFrame() {
    return m_startCenterBlueFrame;
  }

  /** 发车时车头（intake）朝向角：蓝方参考系里 +X 为 0°，朝 neutral zone。 */
  public double startHeadingDegBlueFrame() {
    return 0.0;
  }

  /** 发射前的全部行驶 / 吸球 / 对齐步骤（最后一步一定是回到联盟区的直线 DRIVE）。 */
  public List<Step> driveSteps() {
    return m_driveSteps;
  }

  /** 回到起始线内之后、发射之前的原地瞄准转角（度，正 = 右转），把车尾 shooter 对准 Hub。 */
  public double aimTurnDegrees() {
    return m_aimTurnDegrees;
  }
}
