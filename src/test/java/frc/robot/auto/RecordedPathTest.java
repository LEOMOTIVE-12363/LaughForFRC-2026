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
}
