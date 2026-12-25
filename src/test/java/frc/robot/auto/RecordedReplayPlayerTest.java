package frc.robot.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.Constants;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * {@link RecordedReplayPlayer} 的行为测试：一条录像脚本 + 一个一阶惯性的飞轮模型，
 * 按 20ms 一拍跑完整段回放，断言每一拍下发的输出。
 *
 * <p>飞轮模型：每拍向目标转速靠近 {@code kPeriod / tau} 的比例，tau 越大起转越慢
 * （相当于电量越弱）。tau = 0.2 时 0 到 65 rps 约 0.6 秒进容差，tau = 0.5 时约 1.5 秒。
 *
 * <p>录像的帧时刻比回放的拍早 {@code kFrameLead}，两边不像网格那样对齐——真机上就是如此，
 * 所以每一拍拿到的多半是两帧之间插值出来的中间值。
 */
class RecordedReplayPlayerTest {

  private static final double kPeriod = 0.02;
  private static final double kEps = 1e-6;
  private static final double kFrameLead = 0.0063;
  private static final double kTolerance = Constants.Dumper.kShooterToleranceRps;
  private static final double kFeed = 0.95;
  private static final double kShoot = 65.0;
  private static final double kIdle = 30.0;

  /** 录像脚本：给定时间（秒），返回一帧 (left, right, intake, feed, shooter)。 */
  @FunctionalInterface
  private interface Script {
    double[] at(double t);
  }

  /** 一阶惯性的飞轮。 */
  private static final class Flywheel {
    private final double m_tau;
    private final boolean m_works;
    private double m_rps = 0.0;

    /** works = false 模拟飞轮完全不转（比如电机线掉了），用来测超时放行。 */
    Flywheel(double tau, boolean works) {
      m_tau = tau;
      m_works = works;
    }

    double rps() {
      return m_rps;
    }

    /** 过了一个控制周期。 */
    void step(double target) {
      if (m_works) {
        m_rps += (target - m_rps) * (kPeriod / m_tau);
      }
    }
  }

  /** 一段回放的逐拍记录。 */
  private static final class Trace {
    private final List<Double> m_times = new ArrayList<>();
    private final List<RecordedReplayPlayer.Output> m_outputs = new ArrayList<>();
    private final List<Double> m_actualRps = new ArrayList<>();

    void add(double now, RecordedReplayPlayer.Output out, double actualRps) {
      m_times.add(now);
      m_outputs.add(out);
      m_actualRps.add(actualRps);
    }

    int ticks() {
      return m_times.size();
    }

    double time(int i) {
      return m_times.get(i);
    }

    RecordedReplayPlayer.Output output(int i) {
      return m_outputs.get(i);
    }

    double actualRps(int i) {
      return m_actualRps.get(i);
    }

    double lastTime() {
      return m_times.get(m_times.size() - 1);
    }

    boolean feeding(int i) {
      return m_outputs.get(i).feedDuty() > 0;
    }

    double firstFeedTime() {
      for (int i = 0; i < ticks(); i++) {
        if (feeding(i)) {
          return time(i);
        }
      }
      return Double.NaN;
    }

    /** 整段回放里送球出力的总和（"一共送了多少球"）。 */
    double feedSum() {
      double sum = 0.0;
      for (RecordedReplayPlayer.Output out : m_outputs) {
        sum += out.feedDuty();
      }
      return sum;
    }
  }

  /** 以 20ms 一帧生成录像；最后一帧在 seconds - kFrameLead 处，整段时长就是它。 */
  private static RecordedPath record(double seconds, Script script) {
    List<double[]> frames = new ArrayList<>();
    for (int i = 1; i * kPeriod <= seconds + kEps; i++) {
      double t = i * kPeriod - kFrameLead;
      double[] s = script.at(t);
      frames.add(new double[] {t, s[0], s[1], s[2], s[3], s[4]});
    }
    return RecordedPath.fromFrames(frames);
  }

  /**
   * 按调度器的顺序跑完整段回放：每个周期先 execute（update），同一拍里查 isFinished，
   * 没结束才让飞轮转过一个周期。
   */
  private static Trace replay(RecordedPath path, Flywheel flywheel) {
    RecordedReplayPlayer player = new RecordedReplayPlayer();
    Trace trace = new Trace();
    for (int tick = 0; tick < 5000; tick++) {
      double now = tick * kPeriod;
      RecordedReplayPlayer.Output out = player.update(now, path, flywheel.rps());
      trace.add(now, out, flywheel.rps());
      if (player.isFinished(now, path)) {
        return trace;
      }
      flywheel.step(out.shooterRps());
    }
    throw new AssertionError("回放没有结束");
  }

  /** 不等速、原样回放时每一拍送球出力的总和，也就是录像里一共有多少送球。 */
  private static double recordedFeedSum(RecordedPath path) {
    double sum = 0.0;
    for (int tick = 0; tick * kPeriod < path.getTotalTime() + kEps; tick++) {
      sum += path.sampleAt(tick * kPeriod).feedDuty();
    }
    return sum;
  }

  /** 每一拍送球时，飞轮都必须已经在目标转速的容差里。 */
  private static void assertFeedOnlyAtSpeed(Trace trace) {
    for (int i = 0; i < trace.ticks(); i++) {
      if (trace.feeding(i)) {
        double target = trace.output(i).shooterRps();
        assertTrue(
            Math.abs(trace.actualRps(i) - target) <= kTolerance + kEps,
            "第 " + i + " 拍送球时飞轮只有 " + trace.actualRps(i) + " rps，目标 " + target);
      }
    }
  }

  /** 等速只能让送球往后挪，不能把送球弄丢：总量必须和录像里的一模一样。 */
  private static void assertFeedSumPreserved(Trace trace, RecordedPath path) {
    double recorded = recordedFeedSum(path);
    assertTrue(recorded > 0.0, "录像里得有送球，否则这个测试什么也没测");
    assertEquals(recorded, trace.feedSum(), 1e-6, "送球总量和录像对不上");
  }

  /** 每一拍都和录像原样一致（机构时间轴一次都没落后）。 */
  private static void assertMatchesRecordingTickForTick(Trace trace, RecordedPath path) {
    for (int i = 0; i < trace.ticks(); i++) {
      RecordedPath.Sample want = path.sampleAt(trace.time(i));
      String tick = "第 " + i + " 拍（" + trace.time(i) + " 秒）";
      assertEquals(want.feedDuty(), trace.output(i).feedDuty(), kEps, tick + " 送球被扣住了");
      assertEquals(want.shooterRps(), trace.output(i).shooterRps(), kEps, tick + " 飞轮目标");
      assertEquals(want.leftOutput(), trace.output(i).leftOutput(), kEps, tick + " 左输出");
      assertEquals(want.rightOutput(), trace.output(i).rightOutput(), kEps, tick + " 右输出");
    }
  }

  /** 录像放完之前，底盘始终按原时间轴走，不受等速影响；放完之后底盘停住。 */
  private static void assertDriveFollowsOwnTimeline(Trace trace, RecordedPath path) {
    double total = path.getTotalTime();
    boolean reachedEnd = false;
    for (int i = 0; i < trace.ticks(); i++) {
      double now = trace.time(i);
      if (now < total - kEps) {
        RecordedPath.Sample want = path.sampleAt(now);
        assertEquals(
            want.leftOutput(), trace.output(i).leftOutput(), kEps, "第 " + i + " 拍左输出");
        assertEquals(
            want.rightOutput(), trace.output(i).rightOutput(), kEps, "第 " + i + " 拍右输出");
      } else {
        assertEquals(0.0, trace.output(i).leftOutput(), kEps, "放完之后底盘不该再动");
        assertEquals(0.0, trace.output(i).rightOutput(), kEps, "放完之后底盘不该再动");
        reachedEnd = true;
      }
    }
    assertTrue(reachedEnd, "回放至少应该跑到录像结束");
  }

  /** 没有预起速的录像：1.0 秒起转，1.6~2.4 秒送球（40 拍），3.0 秒停转。 */
  private static double[] shotWithoutPreSpin(double t) {
    boolean feeding = 1.6 <= t && t < 2.4;
    boolean shooting = 1.0 <= t && t < 3.0;
    return new double[] {0.4, 0.4, 0.0, feeding ? kFeed : 0.0, shooting ? kShoot : 0.0};
  }

  /** 开着预起速的录像：全程怠速，3.0 秒起转，3.6~4.4 秒送球（40 拍），4.5 秒回落怠速。 */
  private static double[] shotWithPreSpin(double t) {
    boolean feeding = 3.6 <= t && t < 4.4;
    boolean shooting = 3.0 <= t && t < 4.5;
    return new double[] {0.4, 0.4, 0.0, feeding ? kFeed : 0.0, shooting ? kShoot : kIdle};
  }

  /** 1.0 秒起转、2.0 秒就松手：送球段（1.6~2.0，20 拍）紧挨着目标回落的那一拍。 */
  private static double[] shotWithFallingEdge(double t) {
    boolean feeding = 1.6 <= t && t < 2.0;
    boolean shooting = 1.0 <= t && t < 2.0;
    return new double[] {0.4, 0.4, 0.0, feeding ? kFeed : 0.0, shooting ? kShoot : kIdle};
  }

  /** 兼容旧录像里"飞轮没转、feed 单独低速收球"的片段：0.5~1.0 秒（25 拍）。 */
  private static double[] intakeAssistOnly(double t) {
    boolean feeding = 0.5 <= t && t < 1.0;
    return new double[] {0.4, 0.4, 0.85, feeding ? 0.25 : 0.0, 0.0};
  }

  @Test
  void feedsOnScheduleWhenFlywheelIsAlreadyAtSpeed() {
    // 电量足：录像开始送球之前飞轮就已经在容差里，不用等，每一拍都和录像原样一致
    RecordedPath path = record(4.0, RecordedReplayPlayerTest::shotWithoutPreSpin);
    Trace trace = replay(path, new Flywheel(0.2, true));

    assertMatchesRecordingTickForTick(trace, path);
    assertFeedOnlyAtSpeed(trace);
    assertEquals(4.0, trace.lastTime(), kEps);
  }

  @Test
  void weakBatteryStillGetsTheWholeRecordedFeed() {
    // 电量弱：到 2.5 秒左右才进容差，录像里的送球段（1.6~2.4）早就过了。
    // 旧逻辑这时一拍都送不出去；现在机构时间轴原地等，到速之后把这一发完整放出来。
    RecordedPath path = record(3.0, RecordedReplayPlayerTest::shotWithoutPreSpin);
    Trace trace = replay(path, new Flywheel(0.5, true));

    assertTrue(trace.firstFeedTime() > 2.4, "送球应该晚于录像里送球段的结束时刻");
    assertFeedSumPreserved(trace, path);
    assertFeedOnlyAtSpeed(trace);
    assertDriveFollowsOwnTimeline(trace, path);
    assertTrue(trace.lastTime() >= 3.9, "回放要等机构时间轴放完才结束");
  }

  @Test
  void preSpinRecordingWaitsAgainForTheShot() {
    // 怠速时飞轮早就在 30 rps 的容差里。旧逻辑到了怠速就永久放行，3.6 秒会在约 55 rps 时送球；
    // 现在目标往上跳（30 -> 65）会重新等一次，4.2 秒之后才送。
    RecordedPath path = record(5.0, RecordedReplayPlayerTest::shotWithPreSpin);
    Trace trace = replay(path, new Flywheel(0.5, true));

    assertTrue(trace.firstFeedTime() >= 4.2, "预起速录像也必须等到发射转速才送球");
    assertFeedSumPreserved(trace, path);
    assertFeedOnlyAtSpeed(trace);
    assertDriveFollowsOwnTimeline(trace, path);
  }

  @Test
  void timeoutReleasesTheFeedWhenFlywheelNeverReachesSpeed() {
    // 飞轮完全不转：从起转（1.02 秒那一拍目标变成 65）算起，等满 2 秒就放行，不让整段卡死
    RecordedPath path = record(3.0, RecordedReplayPlayerTest::shotWithoutPreSpin);
    Trace trace = replay(path, new Flywheel(0.2, false));

    double expectedRelease = 1.02 + Constants.Dumper.kRecordedSpinUpTimeoutSec;
    assertTrue(
        Math.abs(trace.firstFeedTime() - expectedRelease) <= kPeriod + kEps,
        "应该在起转后 2 秒放行，实际 " + trace.firstFeedTime());
    assertFeedSumPreserved(trace, path);
    assertDriveFollowsOwnTimeline(trace, path);
  }

  @Test
  void fallingTargetDoesNotHoldTheFeed() {
    // 松开 RT 时目标回落（65 -> 30）。两帧之间有一拍的目标和送球都是插值出来的中间值，
    // 这一拍不该被当成新的一发而扣住送球。
    RecordedPath path = record(2.5, RecordedReplayPlayerTest::shotWithFallingEdge);
    Trace trace = replay(path, new Flywheel(0.2, true));

    assertMatchesRecordingTickForTick(trace, path);
    assertFeedSumPreserved(trace, path);
  }

  @Test
  void feedWithTheFlywheelOffIsNeverHeld() {
    // 飞轮没在转，feed 只可能是收球辅助，不用等
    RecordedPath path = record(2.0, RecordedReplayPlayerTest::intakeAssistOnly);
    Trace trace = replay(path, new Flywheel(0.2, false));

    assertMatchesRecordingTickForTick(trace, path);
    assertFeedSumPreserved(trace, path);
  }

  @Test
  void emptyPathOutputsNothingAndEndsImmediately() {
    RecordedPath path = RecordedPath.fromFrames(List.of());
    RecordedReplayPlayer player = new RecordedReplayPlayer();

    RecordedReplayPlayer.Output out = player.update(0.0, path, 0.0);
    assertEquals(0.0, out.leftOutput(), kEps);
    assertEquals(0.0, out.rightOutput(), kEps);
    assertEquals(0.0, out.feedDuty(), kEps);
    assertEquals(0.0, out.shooterRps(), kEps);
    assertTrue(player.isFinished(0.0, path));
  }
}
