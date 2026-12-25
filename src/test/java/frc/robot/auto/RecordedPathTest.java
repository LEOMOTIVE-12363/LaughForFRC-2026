package frc.robot.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.stream.Stream;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** {@link RecordedPath} 的 CSV 读写与"读哪一份"规则。 */
class RecordedPathTest {

  private static final double kEps = 1e-4;

  @TempDir Path tempDir;

  private static RecordedPath twoFramePath() {
    return RecordedPath.fromFrames(
        List.of(
            new double[] {0.0, 0.5, 0.5, 0.85, 0.0, 0.0},
            new double[] {2.0, 0.0, 0.0, 0.0, 0.95, 65.0}));
  }

  @Test
  void saveThenLoadRoundTrips() throws IOException {
    Path file = tempDir.resolve("auto_recording_1.csv");
    twoFramePath().save(file);

    RecordedPath loaded = RecordedPath.load(file);
    assertEquals(2, loaded.size());
    assertEquals(2.0, loaded.getTotalTime(), kEps);

    // 中间线性插值：t = 1.5 在两帧之间 3/4 处
    RecordedPath.Sample mid = loaded.sampleAt(1.5);
    assertEquals(0.125, mid.leftOutput(), kEps);
    assertEquals(0.7125, mid.feedDuty(), kEps);
    assertEquals(48.75, mid.shooterRps(), kEps);
  }

  @Test
  void saveReplacesAnExistingFileAndLeavesNoTempFileBehind() throws IOException {
    Path file = tempDir.resolve("auto_recording_1.csv");
    Files.writeString(file, "garbage from a previous recording");

    twoFramePath().save(file);

    assertEquals(2, RecordedPath.load(file).size());
    try (Stream<Path> files = Files.list(tempDir)) {
      assertEquals(1, files.count(), "只应该留下正式文件，不该有临时文件");
    }
  }

  @Test
  void loadSkipsBlankCommentAndBrokenLinesAndFillsMissingColumns() throws IOException {
    Path file = tempDir.resolve("broken.csv");
    Files.writeString(
        file,
        String.join(
            "\n",
            "t,left,right,intake,feed,shooter",
            "",
            "# comment",
            "not,a,number",
            "0.5,0.1,0.2",
            "1.0,0.3,0.4,0.0,0.5,30.0",
            ""));

    RecordedPath path = RecordedPath.load(file);

    assertEquals(2, path.size());
    RecordedPath.Sample first = path.sampleAt(0.0);
    assertEquals(0.1, first.leftOutput(), kEps);
    assertEquals(0.0, first.intakeDuty(), kEps);
    assertEquals(0.0, first.shooterRps(), kEps);
  }

  @Test
  void loadDefaultPrefersTheDeployCopy() throws IOException {
    Path deploy = tempDir.resolve("deploy/auto_recording_1.csv");
    Path recorded = tempDir.resolve("home/auto_recording_1.csv");
    Files.createDirectories(deploy.getParent());
    Files.createDirectories(recorded.getParent());
    twoFramePath().save(deploy);
    RecordedPath.fromFrames(
            List.of(
                new double[] {0.0, 0, 0, 0, 0, 0},
                new double[] {1.0, 0, 0, 0, 0, 0},
                new double[] {3.0, 0, 0, 0, 0, 0}))
        .save(recorded);

    assertEquals(2, RecordedPath.loadDefault(deploy, recorded).size());
  }

  @Test
  void loadDefaultFallsBackWhenTheDeployCopyIsEmpty() throws IOException {
    Path deploy = tempDir.resolve("deploy/auto_recording_1.csv");
    Path recorded = tempDir.resolve("home/auto_recording_1.csv");
    Files.createDirectories(deploy.getParent());
    Files.createDirectories(recorded.getParent());
    // 只有个表头的空壳文件
    Files.writeString(deploy, "t,left,right,intake,feed,shooter\n");
    twoFramePath().save(recorded);

    // deploy 那份读不出帧就当没有，不能把机器人上录好的那份挡住
    RecordedPath loaded = RecordedPath.loadDefault(deploy, recorded);
    assertEquals(2, loaded.size());
    assertEquals(65.0, loaded.sampleAt(2.0).shooterRps(), kEps);
  }

  @Test
  void loadDefaultReturnsNullWhenNothingIsUsable() throws IOException {
    Path deploy = tempDir.resolve("deploy/auto_recording_1.csv");
    Path recorded = tempDir.resolve("home/auto_recording_1.csv");
    Files.createDirectories(deploy.getParent());
    Files.createDirectories(recorded.getParent());

    // 两边都没有文件
    assertNull(RecordedPath.loadDefault(deploy, recorded));

    // deploy 里只有坏行，机器人上那份也不存在
    Files.writeString(deploy, "garbage\n");
    assertNull(RecordedPath.loadDefault(deploy, recorded));
    assertTrue(Files.notExists(tempDir.resolve("home/auto_recording_1.csv.tmp")));
  }

  @Test
  void loadSkipsUnsafeValuesBadTimesAndNormalizesTheTimeOrigin() throws IOException {
    Path file = tempDir.resolve("hostile.csv");
    Files.writeString(
        file,
        String.join(
            "\n",
            "t,left,right,intake,feed,shooter",
            // 合法首帧，故意从 10 秒开始；读入后应平移到 0。
            "10.0,0.25,0.25,0.5,0.0,0.0",
            // 非有限值整行丢弃，不能变成 NaN 输出。
            "10.01,NaN,0.25,0.5,0.0,0.0",
            "10.015,0.25,Infinity,0.5,0.0,0.0",
            // 合法第二帧。
            "10.02,0.5,0.4,0.2,0.9,60.0",
            // 占空比 / 飞轮目标越界整行丢弃。
            "10.025,1.5,0.0,0.0,0.0,0.0",
            "10.03,0.25,0.25,-1.2,0.0,0.0",
            "10.04,0.25,0.25,0.5,1.01,0.0",
            "10.05,0.25,-0.25,0.0,-1.01,0.0",
            "10.06,0.25,0.25,0.5,0.2,-1.0",
            "10.07,0.25,0.25,0.5,0.2,121.0",
            // 合法的吐球倒转占空比（负值最低到 -1）。
            "10.08,0.0,0.0,-0.6,-0.6,0.0",
            // 时间倒流和重复时间戳都不能破坏二分查找。
            "10.05,0.9,0.9,0.9,0.9,60.0",
            "10.08,0.9,0.9,0.9,0.9,60.0",
            ""));

    RecordedPath path = RecordedPath.load(file);

    assertEquals(3, path.size(), "只有三行有限、在范围内且时间严格递增的帧能留下");
    assertEquals(0.08, path.getTotalTime(), 1e-9, "总时长从首个有效帧起算");
    RecordedPath.Sample first = path.sampleAt(0.0);
    assertEquals(0.25, first.leftOutput(), 1e-9);
    assertEquals(0.0, first.feedDuty(), 1e-9);
    RecordedPath.Sample reverse = path.sampleAt(0.08);
    assertEquals(-0.6, reverse.intakeDuty(), 1e-9, "合法的反转吐球占空比仍可回放");
    assertEquals(-0.6, reverse.feedDuty(), 1e-9);
    RecordedPath.Sample midpoint = path.sampleAt(0.01);
    assertTrue(
        Double.isFinite(midpoint.leftOutput())
            && midpoint.leftOutput() > 0.25
            && midpoint.leftOutput() < 0.5,
        "坏行不能污染相邻帧之间的插值");
  }
}
