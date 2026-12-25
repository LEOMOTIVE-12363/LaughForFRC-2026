package frc.robot.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.Constants;
import frc.robot.auto.TrenchAutoPlan.Parameters;
import frc.robot.auto.TrenchAutoPlan.ReturnPath;
import frc.robot.auto.TrenchAutoPlan.Side;
import frc.robot.auto.TrenchAutoPlan.Step;
import frc.robot.auto.TrenchAutoPlan.StepKind;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.Test;

/**
 * 用纯数学模拟 {@link TrenchAutoPlan} 生成的相对步骤，核对场地走廊、避障、过线与 shooter 瞄准行为。
 *
 * <p>不碰硬件、不起调度器。把每条指令转成蓝方参考系里的位姿轨迹（X 从本 Alliance Wall 指向
 * neutral zone，Y 指向驾驶员左手边，车头角逆时针为正；turnInPlace 正角度 = 右转 = 角度减小），
 * 在机器人矩形四边上密集取点检查间隙。碰撞检查用的车宽半值 {@link #TEST_HALF_WIDTH_M} 是测试假设值
 * （实车宽未提供），改实车尺寸后同步调它复核。
 */
class TrenchAutoPlanTest {

  private static final double kEps = 1e-6;

  /** 碰撞检查用的机器人半宽假设值（米）。 */
  private static final double TEST_HALF_WIDTH_M = 0.43;

  /** Trench 净宽开口宽 50.34 in。 */
  private static final double TRENCH_OPENING_WIDTH_M = 50.34 * 0.0254;

  /** Hub 结构横向半宽：47 in 的一半再放宽 0.01 m 包络 AprilTag 外沿。 */
  private static final double HUB_HALF_WIDTH_M = 23.5 * 0.0254 + 0.01;

  /** Bump 坡道结构半宽：73 in 的一半。 */
  private static final double BUMP_HALF_WIDTH_M = (73.0 * 0.0254) / 2.0;

  private record Point(double x, double y) {}

  private record Pose(double x, double y, double headingDeg) {
    Pose advanced(double distanceMeters) {
      double rad = Math.toRadians(headingDeg);
      return new Pose(
          x + distanceMeters * Math.cos(rad), y + distanceMeters * Math.sin(rad), headingDeg);
    }

    Pose turned(double turnInPlaceDeg) {
      return new Pose(x, y, headingDeg - turnInPlaceDeg);
    }

    /** 车尾 shooter 方向角（与车头 intake 相差 180°）。 */
    double shooterBearingDeg() {
      return headingDeg + 180.0;
    }

    Point shooterExit(double halfLengthMeters) {
      double rad = Math.toRadians(shooterBearingDeg());
      return new Point(x + halfLengthMeters * Math.cos(rad), y + halfLengthMeters * Math.sin(rad));
    }
  }

  /** 沿整个轨迹累积最差间隙。 */
  private static final class Tracker {
    double minGuardrail = Double.POSITIVE_INFINITY;
    double minHub = Double.POSITIVE_INFINITY;
    double minTrenchOpening = Double.POSITIVE_INFINITY;
    double minMiddleStripClearance = Double.POSITIVE_INFINITY;
    double maxBumpOffsetFromCenter = 0.0;

    void sample(Pose pose, Parameters p, String corridorMode, boolean inMiddlePhase) {
      double halfLen = p.robotHalfLengthMeters();
      double stripFarX = p.startingLineXMeters() + p.stripDepthMeters();
      double trenchY =
          p.side() == Side.LEFT
              ? p.fieldWidthMeters() - p.trenchCenterFromGuardrailMeters()
              : p.trenchCenterFromGuardrailMeters();
      double bumpY =
          p.side() == Side.LEFT
              ? p.fieldWidthMeters() - p.bumpCenterFromGuardrailMeters()
              : p.bumpCenterFromGuardrailMeters();
      double hubYCenter = p.fieldWidthMeters() / 2.0;
      double openHalf = TRENCH_OPENING_WIDTH_M / 2.0;

      for (Point pt : perimeterPoints(pose, halfLen)) {
        minGuardrail = Math.min(minGuardrail, Math.min(pt.y(), p.fieldWidthMeters() - pt.y()));
        minHub =
            Math.min(
                minHub,
                distanceToRect(
                    pt.x(),
                    pt.y(),
                    p.startingLineXMeters(),
                    stripFarX,
                    hubYCenter - HUB_HALF_WIDTH_M,
                    hubYCenter + HUB_HALF_WIDTH_M));

        if (inMiddlePhase) {
          minMiddleStripClearance = Math.min(minMiddleStripClearance, pt.x() - stripFarX);
        }

        if (pt.x() >= p.startingLineXMeters() && pt.x() <= stripFarX) {
          if ("TRENCH".equals(corridorMode)) {
            minTrenchOpening =
                Math.min(
                    minTrenchOpening,
                    Math.min(pt.y() - (trenchY - openHalf), trenchY + openHalf - pt.y()));
          } else if ("BUMP".equals(corridorMode)) {
            maxBumpOffsetFromCenter = Math.max(maxBumpOffsetFromCenter, Math.abs(pt.y() - bumpY));
          }
        }
      }
    }
  }

  private record Simulation(Pose afterDrive, Pose afterAim, Tracker tracker) {}

  @Test
  void optionNamesAreFourStableDistinctLabels() {
    String[] names = {
      TrenchAutoPlan.optionName(Side.LEFT, ReturnPath.BUMP),
      TrenchAutoPlan.optionName(Side.RIGHT, ReturnPath.BUMP),
      TrenchAutoPlan.optionName(Side.LEFT, ReturnPath.TRENCH),
      TrenchAutoPlan.optionName(Side.RIGHT, ReturnPath.TRENCH)
    };
    assertEquals("Trench-Bump Left", names[0]);
    assertEquals("Trench-Bump Right", names[1]);
    assertEquals("Trench-Trench Left", names[2]);
    assertEquals("Trench-Trench Right", names[3]);
    Set<String> unique = new HashSet<>(List.of(names));
    assertEquals(4, unique.size(), "四个自动选项名不能重复");
  }

  @Test
  void leftAndRightAreExactMirrors() {
    for (ReturnPath path : ReturnPath.values()) {
      TrenchAutoPlan left = defaultPlan(Side.LEFT, path);
      TrenchAutoPlan right = defaultPlan(Side.RIGHT, path);

      assertEquals(left.driveSteps().size(), right.driveSteps().size());
      for (int i = 0; i < left.driveSteps().size(); i++) {
        Step l = left.driveSteps().get(i);
        Step r = right.driveSteps().get(i);
        assertEquals(l.kind(), r.kind(), "第 " + i + " 步类型应一致");
        if (l.kind() == StepKind.TURN) {
          assertEquals(l.value(), -r.value(), kEps, "左右转向角应镜像取反");
        } else {
          assertTrue(l.value() > 0.0, "前进距离必须为正");
          assertEquals(l.value(), r.value(), kEps, "左右前进距离应相等");
        }
      }
      assertEquals(left.aimTurnDegrees(), -right.aimTurnDegrees(), kEps, "瞄准转角左右应镜像");
    }
  }

  @Test
  void leftBumpBackFollowsForwardThenRightIntakeThenRightBackThenShoot() {
    TrenchAutoPlan plan = defaultPlan(Side.LEFT, ReturnPath.BUMP);
    List<Step> steps = plan.driveSteps();

    assertEquals(StepKind.DRIVE, steps.get(0).kind(), "第一段应直行穿 Trench");
    assertTrue(steps.get(0).value() > 0.0);
    assertEquals(StepKind.TURN, steps.get(1).kind());
    assertTrue(steps.get(1).value() > 0.0, "左侧去吸球应向右转（正角度）");
    assertEquals(StepKind.INTAKE_DRIVE, steps.get(2).kind(), "转完之后应收球前进");
    assertEquals(StepKind.DRIVE, steps.get(steps.size() - 1).kind(), "最后一步应是直穿回联盟区");

    Pose beforeReturn = simulatePlain(plan, steps.subList(0, steps.size() - 1));
    double yBumpLeft =
        plan.parameters().fieldWidthMeters() - plan.parameters().bumpCenterFromGuardrailMeters();
    assertEquals(
        Math.cos(Math.toRadians(beforeReturn.headingDeg())), -1.0, kEps, "回来前车头应朝 -X");
    assertEquals(yBumpLeft, beforeReturn.y(), 0.02, "Bump 返回应落在左 Bump 坡道中心线附近");

    assertEveryIntakeStepMovesTowardFieldCenter(plan);
  }

  @Test
  void everyIntakeDriveMovesTowardFieldMiddle() {
    for (Side side : Side.values()) {
      for (ReturnPath path : ReturnPath.values()) {
        assertEveryIntakeStepMovesTowardFieldCenter(defaultPlan(side, path));
      }
    }
  }

  @Test
  void startPlacementIsAtOuterFieldEdgeInsideTrenchNotBetweenTrenchAndHub() {
    double openHalf = TRENCH_OPENING_WIDTH_M / 2.0;
    for (Side side : Side.values()) {
      for (ReturnPath path : ReturnPath.values()) {
        Parameters p = Parameters.fromConstants(side, path);
        TrenchAutoPlan plan = new TrenchAutoPlan(p);
        TrenchAutoPlan.Point start = plan.startCenterBlueFrame();
        Pose startPose = new Pose(start.x(), start.y(), plan.startHeadingDegBlueFrame());

        assertEquals(
            0.0, plan.startHeadingDegBlueFrame(), kEps, "发车 intake 应朝 +X（neutral zone）");

        List<Point> corners = corners(startPose, p.robotHalfLengthMeters());
        double maxX = corners.stream().mapToDouble(Point::x).max().orElseThrow();
        assertTrue(
            maxX <= p.startingLineXMeters() && maxX >= p.startingLineXMeters() - 0.15,
            side + "：发车应在起始线后缘（前保险杠贴线后方 15 cm 内）");

        double trenchCenterY =
            side == Side.LEFT
                ? p.fieldWidthMeters() - p.trenchCenterFromGuardrailMeters()
                : p.trenchCenterFromGuardrailMeters();
        assertTrue(
            Math.min(start.y(), p.fieldWidthMeters() - start.y()) < 0.7,
            side + "：发车中心必须贴场地最外边缘（护栏侧），不能靠中间");
        for (Point c : corners) {
          assertTrue(
              Math.abs(c.y() - trenchCenterY) < openHalf - 0.15,
              side + "：发车时车角超出外侧 Trench 走廊（太靠近 Trench–Hub 中间或护栏）");
        }
      }
    }
  }

  @Test
  void allDefaultRoutesClearObstaclesCrossBackOverLineAndAimShooterAtHub() {
    for (Side side : Side.values()) {
      for (ReturnPath path : ReturnPath.values()) {
        String label = side + "/" + path;
        Parameters p = Parameters.fromConstants(side, path);
        TrenchAutoPlan plan = new TrenchAutoPlan(p);

        Simulation sim = simulateFull(plan);
        Tracker t = sim.tracker();

        assertTrue(t.minGuardrail >= 0.05, label + "：扫到护栏余量不足 " + t.minGuardrail);
        assertTrue(t.minHub >= 0.30, label + "：离 Hub 太近 " + t.minHub);
        assertTrue(
            t.minTrenchOpening >= 0.05, label + "：穿 Trench 净宽余量不足 " + t.minTrenchOpening);
        assertTrue(
            t.minMiddleStripClearance >= 0.20,
            label + "：中段转向/吸球离障碍带远边太近 " + t.minMiddleStripClearance);

        if (path == ReturnPath.BUMP) {
          assertTrue(
              t.maxBumpOffsetFromCenter <= BUMP_HALF_WIDTH_M - 0.15,
              label + "：Bump 返回偏离坡道过远 " + t.maxBumpOffsetFromCenter);
        }

        for (Point c : corners(sim.afterDrive(), p.robotHalfLengthMeters())) {
          assertTrue(
              c.x() < p.startingLineXMeters() - 0.2,
              label + "：车还没完全过起始线就要发射，角点 X=" + c.x());
        }

        Pose afterAim = sim.afterAim();
        Point exit = afterAim.shooterExit(p.robotHalfLengthMeters());
        assertTrue(exit.x() < p.startingLineXMeters(), label + "：瞄准后 shooter 出口应在联盟区侧");

        double noseDot =
            (exit.x() - afterAim.x()) * Math.cos(Math.toRadians(afterAim.headingDeg()))
                + (exit.y() - afterAim.y()) * Math.sin(Math.toRadians(afterAim.headingDeg()));
        assertTrue(noseDot < 0.0, label + "：shooter 必须在车尾一侧");

        double rad = Math.toRadians(afterAim.shooterBearingDeg());
        double dx = Math.cos(rad);
        double dy = Math.sin(rad);
        assertTrue(dx > 0.2, label + "：shooter 朝 +X 分量应朝 Hub 方向，实际 dx=" + dx);
        double toHubX = p.hubTargetXMeters() - exit.x();
        double toHubY = p.hubTargetYMeters() - exit.y();
        double projection = toHubX * dx + toHubY * dy;
        double perpendicular = Math.abs(toHubX * dy - toHubY * dx);
        assertTrue(projection > 1.0, label + "：Hub 应在 shooter 正前方而不是背后");
        assertEquals(0.0, perpendicular, kEps, label + "：瞄准后 shooter 射线应正对 Hub 参考点");
      }
    }
  }

  @Test
  void trenchReturnDrivesBackThroughTrenchOnSameSide() {
    for (Side side : Side.values()) {
      TrenchAutoPlan plan = defaultPlan(side, ReturnPath.TRENCH);
      List<Step> steps = plan.driveSteps();
      assertEquals(StepKind.TURN, steps.get(steps.size() - 2).kind());
      assertEquals(StepKind.DRIVE, steps.get(steps.size() - 1).kind());

      Pose beforeReturn = simulatePlain(plan, steps.subList(0, steps.size() - 1));
      double trenchCenterY =
          side == Side.LEFT
              ? plan.parameters().fieldWidthMeters()
                  - plan.parameters().trenchCenterFromGuardrailMeters()
              : plan.parameters().trenchCenterFromGuardrailMeters();
      assertTrue(
          Math.abs(beforeReturn.y() - trenchCenterY)
              <= plan.parameters().trenchReturnLaneOffsetMeters() + kEps,
          "穿 Trench 回来前车中心应回到 Trench 走廊内");
      assertEquals(Math.cos(Math.toRadians(beforeReturn.headingDeg())), -1.0, kEps);
    }
  }

  @Test
  void aimAngleIsComputedFromPositionNotHardcoded() {
    Parameters base = Parameters.fromConstants(Side.LEFT, ReturnPath.BUMP);
    Parameters deeper =
        withDriveClearance(
            base, base.trenchReturnLaneOffsetMeters(), base.shootLineClearanceMeters() + 0.5);

    TrenchAutoPlan plan = new TrenchAutoPlan(deeper);
    Simulation sim = simulateFull(plan);
    Pose afterAim = sim.afterAim();
    Point exit = afterAim.shooterExit(deeper.robotHalfLengthMeters());

    double rad = Math.toRadians(afterAim.shooterBearingDeg());
    double dx = Math.cos(rad);
    double dy = Math.sin(rad);
    double perpendicular =
        Math.abs(
            (deeper.hubTargetXMeters() - exit.x()) * dy
                - (deeper.hubTargetYMeters() - exit.y()) * dx);
    assertEquals(0.0, perpendicular, kEps, "改了回场距离后瞄准角仍应自动对准 Hub");
    assertTrue(sim.afterDrive().x() < deeper.startingLineXMeters());
  }

  @Test
  void driveAndAimTimeoutBudgetLeavesRoomForShotInsideFifteenSeconds() {
    // 发射窗口 kShotWindowSec 现为 2.0 s：10 + 2 + 2 = 14 s < 15 s 自动阶段
    double preShotBudget =
        Constants.AutoTrench.kDrivePhaseTimeoutSec + Constants.AutoTrench.kAimTurnTimeoutSec;
    assertTrue(preShotBudget <= 12.0, "发射前总预算（含瞄准）必须 ≤ 12 s，给 2 s 发射和余量留空间");
  }

  @Test
  void invalidParametersFailFastWithIllegalArgument() {
    Parameters trench = Parameters.fromConstants(Side.LEFT, ReturnPath.TRENCH);
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new TrenchAutoPlan(
                withDriveClearance(
                    trench,
                    trench.intakeDistanceTrenchReturnMeters() + 0.1,
                    trench.shootLineClearanceMeters())));

    Parameters bump = Parameters.fromConstants(Side.LEFT, ReturnPath.BUMP);
    Parameters tinyIntake =
        new Parameters(
            bump.side(),
            bump.returnPath(),
            bump.fieldWidthMeters(),
            bump.startingLineXMeters(),
            bump.stripDepthMeters(),
            bump.trenchCenterFromGuardrailMeters(),
            bump.bumpCenterFromGuardrailMeters(),
            bump.hubTargetXMeters(),
            bump.robotHalfLengthMeters(),
            bump.startBumperBehindLineMeters(),
            bump.exitMarginMeters(),
            bump.intakeNudgeTurnDeg(),
            bump.intakeNudgeMeters(),
            0.05,
            bump.intakeDistanceTrenchReturnMeters(),
            bump.trenchReturnLaneOffsetMeters(),
            bump.shootLineClearanceMeters());
    assertThrows(IllegalArgumentException.class, () -> new TrenchAutoPlan(tinyIntake));
  }

  @Test
  void nullOrNonFiniteInputsAreRejected() {
    assertThrows(
        IllegalArgumentException.class,
        () -> TrenchAutoPlan.optionName(null, ReturnPath.BUMP));
    assertThrows(IllegalArgumentException.class, () -> TrenchAutoPlan.optionName(Side.LEFT, null));
    assertThrows(
        IllegalArgumentException.class,
        () -> TrenchAutoPlan.Parameters.fromConstants(null, ReturnPath.BUMP));

    Parameters b = Parameters.fromConstants(Side.LEFT, ReturnPath.BUMP);
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new Parameters(
                b.side(),
                b.returnPath(),
                Double.NaN,
                b.startingLineXMeters(),
                b.stripDepthMeters(),
                b.trenchCenterFromGuardrailMeters(),
                b.bumpCenterFromGuardrailMeters(),
                b.hubTargetXMeters(),
                b.robotHalfLengthMeters(),
                b.startBumperBehindLineMeters(),
                b.exitMarginMeters(),
                b.intakeNudgeTurnDeg(),
                b.intakeNudgeMeters(),
                b.intakeDistanceBumpReturnMeters(),
                b.intakeDistanceTrenchReturnMeters(),
                b.trenchReturnLaneOffsetMeters(),
                b.shootLineClearanceMeters()));
  }

  // ------------------------------------------------------------------
  // 模拟与几何工具
  // ------------------------------------------------------------------

  private static Parameters withDriveClearance(
      Parameters b, double laneOffset, double shootLineClearance) {
    return new Parameters(
        b.side(),
        b.returnPath(),
        b.fieldWidthMeters(),
        b.startingLineXMeters(),
        b.stripDepthMeters(),
        b.trenchCenterFromGuardrailMeters(),
        b.bumpCenterFromGuardrailMeters(),
        b.hubTargetXMeters(),
        b.robotHalfLengthMeters(),
        b.startBumperBehindLineMeters(),
        b.exitMarginMeters(),
        b.intakeNudgeTurnDeg(),
        b.intakeNudgeMeters(),
        b.intakeDistanceBumpReturnMeters(),
        b.intakeDistanceTrenchReturnMeters(),
        laneOffset,
        shootLineClearance);
  }

  private static TrenchAutoPlan defaultPlan(Side side, ReturnPath path) {
    return new TrenchAutoPlan(Parameters.fromConstants(side, path));
  }

  private static Simulation simulateFull(TrenchAutoPlan plan) {
    Parameters p = plan.parameters();
    TrenchAutoPlan.Point start = plan.startCenterBlueFrame();
    Pose pose = new Pose(start.x(), start.y(), plan.startHeadingDegBlueFrame());
    Tracker tracker = new Tracker();
    List<Step> driveSteps = plan.driveSteps();

    for (int i = 0; i < driveSteps.size(); i++) {
      String corridor = corridorForStep(plan, i);
      boolean middle = i > 0 && i < driveSteps.size() - 1;
      pose = applyStepTracked(p, pose, driveSteps.get(i), corridor, middle, tracker);
    }
    Pose afterDrive = pose;
    pose =
        applyStepTracked(
            p, pose, new Step(StepKind.TURN, plan.aimTurnDegrees()), "NONE", false, tracker);
    return new Simulation(afterDrive, pose, tracker);
  }

  private static Pose simulatePlain(TrenchAutoPlan plan, List<Step> steps) {
    Pose pose =
        new Pose(
            plan.startCenterBlueFrame().x(),
            plan.startCenterBlueFrame().y(),
            plan.startHeadingDegBlueFrame());
    for (Step step : steps) {
      pose = applyStepPlain(pose, step);
    }
    return pose;
  }

  private static String corridorForStep(TrenchAutoPlan plan, int index) {
    List<Step> driveSteps = plan.driveSteps();
    if (index == 0) {
      return "TRENCH";
    }
    if (index == driveSteps.size() - 1) {
      return plan.parameters().returnPath() == ReturnPath.BUMP ? "BUMP" : "TRENCH";
    }
    return "NONE";
  }

  private static Pose applyStepPlain(Pose start, Step step) {
    if (step.kind() == StepKind.TURN) {
      return start.turned(step.value());
    }
    return start.advanced(step.value());
  }

  private static Pose applyStepTracked(
      Parameters p, Pose start, Step step, String corridor, boolean middle, Tracker tracker) {
    if (step.kind() == StepKind.TURN) {
      int n = Math.max(1, (int) Math.ceil(Math.abs(step.value()) * 2.0));
      for (int i = 0; i <= n; i++) {
        tracker.sample(start.turned(step.value() * i / n), p, corridor, middle);
      }
    } else {
      int n = Math.max(1, (int) Math.ceil(Math.abs(step.value()) / 0.01));
      for (int i = 0; i <= n; i++) {
        tracker.sample(start.advanced(step.value() * i / n), p, corridor, middle);
      }
    }
    return applyStepPlain(start, step);
  }

  private static void assertEveryIntakeStepMovesTowardFieldCenter(TrenchAutoPlan plan) {
    Parameters p = plan.parameters();
    double centerY = p.fieldWidthMeters() / 2.0;
    Pose pose =
        new Pose(
            plan.startCenterBlueFrame().x(),
            plan.startCenterBlueFrame().y(),
            plan.startHeadingDegBlueFrame());
    int intakeCount = 0;
    for (Step step : plan.driveSteps()) {
      if (step.kind() == StepKind.INTAKE_DRIVE) {
        Pose next = pose.advanced(step.value());
        double d0 = Math.abs(pose.y() - centerY);
        double d1 = Math.abs(next.y() - centerY);
        assertTrue(d1 < d0 - 0.05, "吸球行驶段应让车向场心靠近，而不是远离场心");
        intakeCount++;
      }
      pose = applyStepPlain(pose, step);
    }
    assertTrue(intakeCount > 0, "每条路线都必须有边开边吸的步骤");
  }

  private static List<Point> corners(Pose pose, double halfLengthMeters) {
    double rad = Math.toRadians(pose.headingDeg());
    double c = Math.cos(rad);
    double s = Math.sin(rad);
    double[] us = {-halfLengthMeters, halfLengthMeters};
    double[] vs = {-TEST_HALF_WIDTH_M, TEST_HALF_WIDTH_M};
    return List.of(
        new Point(pose.x() + us[0] * c - vs[0] * s, pose.y() + us[0] * s + vs[0] * c),
        new Point(pose.x() + us[1] * c - vs[0] * s, pose.y() + us[1] * s + vs[0] * c),
        new Point(pose.x() + us[1] * c - vs[1] * s, pose.y() + us[1] * s + vs[1] * c),
        new Point(pose.x() + us[0] * c - vs[1] * s, pose.y() + us[0] * s + vs[1] * c));
  }

  private static List<Point> perimeterPoints(Pose pose, double halfLengthMeters) {
    List<Point> corners = corners(pose, halfLengthMeters);
    List<Point> points = new ArrayList<>();
    for (int i = 0; i < 4; i++) {
      Point a = corners.get(i);
      Point b = corners.get((i + 1) % 4);
      for (int k = 0; k < 20; k++) {
        double t = k / 20.0;
        points.add(new Point(a.x() + (b.x() - a.x()) * t, a.y() + (b.y() - a.y()) * t));
      }
    }
    return points;
  }

  private static double distanceToRect(
      double px, double py, double x0, double x1, double y0, double y1) {
    double dx = Math.max(Math.max(x0 - px, 0.0), px - x1);
    double dy = Math.max(Math.max(y0 - py, 0.0), py - y1);
    if (dx == 0.0 && dy == 0.0) {
      return -Math.min(Math.min(px - x0, x1 - px), Math.min(py - y0, y1 - py));
    }
    return Math.hypot(dx, dy);
  }
}
