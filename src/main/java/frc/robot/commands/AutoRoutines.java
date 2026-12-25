package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants;
import frc.robot.Tunables;
import frc.robot.auto.PlayRecordingCommand;
import frc.robot.auto.TrenchAutoPlan;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.DumperSubsystem;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.function.IntSupplier;
import java.util.function.Supplier;

/**
 * 自动阶段的"雏形"：几个可以直接跑、也可以拿来改的成套动作。
 *
 * <p>设计原则：
 *
 * <ul>
 *   <li>每个自动都是一个 {@link Command}，可以单独跑、也可以嵌套组合
 *   <li>标定路线写在方法里；比赛用的距离、方向和自动发射转速在 Elastic 调整
 *   <li>先不用 PathPlanner：距离+角度的组合已经能覆盖大部分"起点固定"的自动
 * </ul>
 *
 * <p>调试顺序建议：先跑 {@link #driveTest()} 把距离和角度标定准，
 * 再跑 {@link #shootOnly()} 确认发射时序，最后拼 {@link #driveAndShoot()}。
 */
public class AutoRoutines {

  /** 自动直线行驶方向；Elastic 选择项与这里的符号一一对应。 */
  public enum DriveDirection {
    FORWARD(1.0),
    BACKWARD(-1.0);

    private final double m_sign;

    DriveDirection(double sign) {
      m_sign = sign;
    }

    double signedDistance(double distanceMeters) {
      return m_sign * distanceMeters;
    }
  }

  /**
   * 自动里"发射这一发"的时间窗（秒）：飞轮上速 + 喂球 + 出球的总上限。
   *
   * <p>{@code shootCommand()} 自己永远不会结束（按多久打多久），所以自动里必须用
   * {@code withTimeout} 给它收尾。两套带发射的自动共用这一个值，改一处就够。
   * 球还没出去就停了就加长；球出去了还在空转就缩短。实车上调。
   */
  private static final double kShotWindowSec = 2.0;

  private final DriveSubsystem m_drive;
  private final DumperSubsystem m_dumper;
  private final Supplier<DriveDirection> m_driveDirection;

  public AutoRoutines(
      DriveSubsystem drive, DumperSubsystem dumper, Supplier<DriveDirection> driveDirection) {
    m_drive = drive;
    m_dumper = dumper;
    m_driveDirection = driveDirection;
  }

  /** 到实际执行这一步时才读面板，使用最新的距离和方向。 */
  private Command driveSelectedDistance() {
    return Commands.defer(
            () -> {
              DriveDirection direction = m_driveDirection.get();
              if (direction == null) {
                direction = DriveDirection.BACKWARD;
              }
              return m_drive.driveDistance(
                  direction.signedDistance(Tunables.autoDriveDistanceMeters));
            },
            Set.of(m_drive))
        .withName("Drive/SelectedDistance");
  }

  // ------------------------------------------------------------------
  // 基础动作
  // ------------------------------------------------------------------

  public Command none() {
    return Commands.none().withName("Auto/None");
  }

  /**
   * 标定专用：前进 2 米 -> 右转 90 度 -> 前进 1 米。
   *
   * <p>用卷尺量实际走出的距离、用量角器看转过的角度：
   *
   * <ul>
   *   <li>距离普遍偏大/偏小 —— 改 {@code kDriveGearRatio} 或 {@code kWheelDiameterMeters}
   *   <li>角度偏小 —— 把 {@code kTrackWidthMeters} 调大（打滑会让实际转角偏小）
   * </ul>
   */
  public Command driveTest() {
    return Commands.sequence(
            m_drive.driveDistance(2.0), m_drive.turnInPlace(90.0), m_drive.driveDistance(1.0))
        .withName("Auto/DriveTest");
  }

  /**
   * 静止发射：原地把飞轮拉起来，到速后喂球，时间窗 {@code kShotWindowSec} 用完就停。
   *
   * <p>窗口长度怎么调，见 {@code kShotWindowSec} 的说明。
   */
  public Command shootOnly() {
    return Commands.sequence(
            m_dumper.autoShootCommand().withTimeout(kShotWindowSec),
            Commands.runOnce(m_dumper::stopAll))
        .withName("Auto/ShootOnly");
  }

  /**
   * 按 Elastic 选择的方向和距离行驶 -> 到位 -> 以自动专用转速发射。
   *
   * <p>出发前就把预起速打开，飞轮在路上先转到怠速，到位后从怠速继续往自动发射转速拉，
   * 比从零开始快。预起速是怠速而不是发射转速，所以到位后仍然要等一次到速；
   * 发射的时间窗和 {@link #shootOnly()} 共用 {@code kShotWindowSec}。
   */
  public Command driveAndShoot() {
    return Commands.sequence(
            Commands.runOnce(() -> m_dumper.setPreSpin(true)),
            driveSelectedDistance(),
            m_dumper.autoShootCommand().withTimeout(kShotWindowSec),
            Commands.runOnce(() -> m_dumper.setPreSpin(false)))
        .withName("Auto/DriveAndShoot");
  }

  /**
   * 按 Elastic 选择的方向和距离边开边吸。
   *
   * <p>这里必须用 {@code raceWith} 而不是 {@code alongWith}：
   * {@code intakeCommand()} 是 startEnd 命令，<b>永远不会自己结束</b>，
   * 而 {@code alongWith} 要等所有命令都结束——那样整组会一直挂着，自动永远走不完。
   * {@code raceWith} 是"谁先结束就整体结束"，正好是这里要的。
   */
  public Command driveAndIntake() {
    return driveSelectedDistance()
        .raceWith(m_dumper.intakeCommand())
        .withName("Auto/DriveAndIntake");
  }

  /**
   * Trench 自动：从选定左 / 右外侧 Trench 出发穿进 neutral zone，朝场心开 intake 吸球，
   * 再从同侧 Bump 翻越回来（或从同侧 Trench 穿回来），整车越过起始线回到联盟区后，
   * 把车尾 shooter 原地转到正对 Hub，以自动专用转速发射。
   *
   * <p>路线几何由纯逻辑类 {@link TrenchAutoPlan} 计算（有单测），这里只负责把步骤翻译成命令。
   * 方向与 Auto Drive Direction 下拉框无关：发车时 intake 朝 neutral zone（前进 = 车头），
   * shooter 在车尾，所以瞄准时转的是车尾方向。左 / 右按面对 neutral zone 时的车体左右算，红蓝通用。
   *
   * <p>时序保护：行驶超时 kDrivePhaseTimeoutSec（10 s）+ 瞄准超时 kAimTurnTimeoutSec（2 s）
   * + 发射窗口 kShotWindowSec（2 s）合计最多 14 s，小于 15 s。预起速从发车就打开，
   * 发射转速只读 Elastic 的 Auto Shooter Target Speed。结束或被打断都会停机构和底盘。
   */
  public Command trenchCollectAndShoot(
      TrenchAutoPlan.Side side, TrenchAutoPlan.ReturnPath returnPath) {
    TrenchAutoPlan plan =
        new TrenchAutoPlan(TrenchAutoPlan.Parameters.fromConstants(side, returnPath));

    List<Command> driveCommands = new ArrayList<>();
    for (TrenchAutoPlan.Step step : plan.driveSteps()) {
      switch (step.kind()) {
        case DRIVE -> driveCommands.add(m_drive.driveDistance(step.value()));
        case TURN -> driveCommands.add(m_drive.turnInPlace(step.value()));
        case INTAKE_DRIVE ->
            driveCommands.add(
                m_drive.driveDistance(step.value()).raceWith(m_dumper.intakeCommand()));
      }
    }

    Command drivePhase =
        Commands.sequence(driveCommands.toArray(Command[]::new))
            .withTimeout(Constants.AutoTrench.kDrivePhaseTimeoutSec);

    return Commands.sequence(
            Commands.runOnce(() -> m_dumper.setPreSpin(true)),
            drivePhase,
            m_drive
                .turnInPlace(plan.aimTurnDegrees())
                .withTimeout(Constants.AutoTrench.kAimTurnTimeoutSec),
            m_dumper.autoShootCommand().withTimeout(kShotWindowSec))
        .finallyDo(
            () -> {
              m_dumper.stopAll();
              m_drive.stop();
            })
        .withName("Auto/" + TrenchAutoPlan.optionName(side, returnPath));
  }

  // ------------------------------------------------------------------
  // 录一遍就能用的免标定方案
  // ------------------------------------------------------------------

  /**
   * 重放指定槽位的录制路径（见 {@link frc.robot.auto.PathRecorder}）。
   *
   * <p>不需要标定减速比和轮径：录的是当时真正下发的输出，原样重放。
   *
   * @param slot 1~3，对应 auto_recording_1/2/3.csv
   */
  public Command recordedPath(int slot) {
    return new PlayRecordingCommand(m_drive, m_dumper, slot).withName("Auto/Rec" + slot);
  }

  /** 自动开始时才决定槽位：读十字键当前选中的那一条。 */
  public Command recordedPath(IntSupplier slotSupplier) {
    return new PlayRecordingCommand(m_drive, m_dumper, slotSupplier).withName("Auto/RecSelected");
  }
}
