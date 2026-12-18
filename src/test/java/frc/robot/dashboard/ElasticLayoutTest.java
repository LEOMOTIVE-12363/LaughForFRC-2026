package frc.robot.dashboard;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import frc.robot.Constants;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Elastic 布局文件（{@code src/main/deploy/elastic-layout.json}）的结构校验。
 *
 * <p>Elastic 2026.1.1 读布局时类型卡得很死：控件的 {@code x / y / width / height} 和滑条的
 * {@code min_value / max_value} 必须是 JSON <b>浮点数</b>，写成整数会被当成没有——位置回退成 0、
 * 尺寸回退成一格，控件全叠在左上角，滑条范围变成 -1 ~ 1。文件能解析、能下载都不代表能用，
 * 所以在这里按 Elastic 的读法逐项验。
 */
class ElasticLayoutTest {

  /** Gradle 跑测试时的工作目录就是工程根。 */
  private static final Path kLayoutPath = Path.of("src/main/deploy/elastic-layout.json");

  private static final int kGridSize = 128;

  /** 布局里每个控件的位置和尺寸。 */
  private record Rect(double x, double y, double width, double height) {
    boolean overlaps(Rect other) {
      return x < other.x + other.width
          && other.x < x + width
          && y < other.y + other.height
          && other.y < y + height;
    }
  }

  /** 机器人真的会发布的 key。布局里写了别的 topic，多半是拼错了。 */
  private static final Set<String> kPublishedTopics =
      Set.of(
          // 可改
          "/Dashboard/Shooter/Setpoint/NormalRps",
          "/Dashboard/Shooter/Setpoint/EjectRps",
          "/Dashboard/Shooter/Setpoint/IdleRps",
          "/Dashboard/Shooter/AntiJam",
          "/Dashboard/Dumper/FeedDuty",
          "/Dashboard/Dumper/IntakeDuty",
          // 只读
          "/Dashboard/Intake/RPS",
          "/Dashboard/Feed/RPS",
          "/Dashboard/Shooter/RPS",
          "/Dashboard/Shooter/TargetRps",
          "/Dashboard/Shooter/ErrorRps",
          "/Dashboard/Shooter/AtSpeed",
          "/Dashboard/Drive/Flipped",
          "/Dashboard/Auto/Recording",
          "/Dashboard/Auto/Slot",
          "/Drive/LeftMeters",
          "/Drive/RightMeters",
          "/Drive/Flipped",
          "/Dumper/ShooterRps",
          "/Dumper/ShooterTargetRps",
          "/Dumper/ShooterAtSpeed",
          "/Dumper/PreSpin",
          "/Recorder/Recording",
          "/Recorder/ElapsedSeconds",
          "/Recorder/Frames",
          "/Recorder/Slot",
          "/SmartDashboard/Auto Selector");

  private JsonNode m_root;

  @BeforeEach
  void loadLayout() throws IOException {
    assertTrue(Files.isRegularFile(kLayoutPath), "找不到布局文件：" + kLayoutPath.toAbsolutePath());
    m_root = new ObjectMapper().readTree(Files.readString(kLayoutPath));
  }

  @Test
  void topLevelStructureMatchesWhatElasticExports() {
    assertTrue(m_root.path("version").isNumber(), "version 要是数字");
    assertEquals(kGridSize, m_root.path("grid_size").asInt(), "grid_size 应为 128");
    assertTrue(m_root.path("tabs").isArray(), "tabs 要是数组");
    assertTrue(!m_root.path("tabs").isEmpty(), "至少要有一个页签");

    for (JsonNode tab : m_root.path("tabs")) {
      assertTrue(!tab.path("name").asText().isEmpty(), "页签要有名字");
      JsonNode grid = tab.path("grid_layout");
      assertTrue(grid.path("layouts").isArray(), "grid_layout.layouts 要是数组");
      assertTrue(grid.path("containers").isArray(), "grid_layout.containers 要是数组");
    }
  }

  @Test
  void widgetGeometryIsWrittenAsFloatingPointOnTheGrid() {
    for (Widget widget : widgets()) {
      String where = describe(widget);
      Rect rect = readRect(widget.container(), where);
      for (double edge : new double[] {rect.x(), rect.y(), rect.width(), rect.height()}) {
        assertEquals(0.0, edge % kGridSize, where + "：位置和尺寸都要落在 128 的网格上");
      }
      assertTrue(rect.width() >= kGridSize && rect.height() >= kGridSize, where + "：至少占一格");
    }
  }

  @Test
  void widgetsDoNotOverlap() {
    List<Widget> widgets = widgets();
    for (int i = 0; i < widgets.size(); i++) {
      // 同一个页签里的控件两两比较
      Rect a = readRect(widgets.get(i).container(), describe(widgets.get(i)));
      for (int j = i + 1; j < widgets.size(); j++) {
        if (!widgets.get(i).tab().equals(widgets.get(j).tab())) {
          continue;
        }
        Rect b = readRect(widgets.get(j).container(), describe(widgets.get(j)));
        assertTrue(
            !a.overlaps(b), describe(widgets.get(i)) + " 和 " + describe(widgets.get(j)) + " 重叠");
      }
    }
  }

  @Test
  void everyWidgetPointsAtATopicTheRobotPublishes() {
    for (Widget widget : widgets()) {
      String topic = widget.container().path("properties").path("topic").asText();
      assertTrue(
          kPublishedTopics.contains(topic), describe(widget) + "：topic 不是机器人发布的 key");
    }
  }

  @Test
  void flywheelTargetSpeedAndAntiJamAreOnTheLayout() {
    assertTrue(
        widgets().stream()
            .anyMatch(
                w ->
                    "Number Slider".equals(w.type())
                        && w.topic().equals("/Dashboard/Shooter/Setpoint/NormalRps")),
        "布局里要有飞轮目标转速滑条");
    assertTrue(
        widgets().stream()
            .anyMatch(
                w ->
                    "Toggle Switch".equals(w.type())
                        && w.topic().equals("/Dashboard/Shooter/AntiJam")),
        "布局里要有反卡球开关");
  }

  @Test
  void sliderBoundsAreFloatingPointAndItsTicksLandOnWholeRps() {
    for (Widget widget : widgets()) {
      if (!"Number Slider".equals(widget.type())) {
        continue;
      }
      String where = describe(widget);
      JsonNode properties = widget.container().path("properties");
      assertEquals(
          "double", properties.path("data_type").asText(), where + "：滑条读的应是 double");

      double min = readFloatingPoint(properties, "min_value", where);
      double max = readFloatingPoint(properties, "max_value", where);
      assertTrue(min < max, where + "：min_value 应小于 max_value");

      JsonNode divisionsNode = properties.path("divisions");
      assertTrue(divisionsNode.isIntegralNumber(), where + "：divisions 要写成整数");
      int divisions = divisionsNode.asInt();
      assertTrue(divisions >= 2, where + "：divisions 至少 2 个刻度");

      // Elastic 的步进 = (max - min) / (divisions - 1)，而且每个刻度都画一个标签。
      // 步进取整数，默认目标转速才正好落在刻度上
      double step = (max - min) / (divisions - 1);
      assertEquals(0.0, step % 1.0, where + "：步进应是整数 rps，实际 " + step);
      assertEquals(
          0.0, (Constants.Dumper.kShooterRps - min) % step, where + "：默认转速应落在刻度上");
    }
  }

  // ------------------------------------------------------------------
  // 工具
  // ------------------------------------------------------------------

  private record Widget(String tab, JsonNode container, String type, String topic) {}

  private List<Widget> widgets() {
    List<Widget> widgets = new ArrayList<>();
    for (JsonNode tab : m_root.path("tabs")) {
      for (JsonNode container : tab.path("grid_layout").path("containers")) {
        widgets.add(
            new Widget(
                tab.path("name").asText(),
                container,
                container.path("type").asText(),
                container.path("properties").path("topic").asText()));
      }
    }
    return widgets;
  }

  private static String describe(Widget widget) {
    return "\"" + widget.container().path("title").asText() + "\"（" + widget.topic() + "）";
  }

  private static Rect readRect(JsonNode container, String where) {
    return new Rect(
        readFloatingPoint(container, "x", where),
        readFloatingPoint(container, "y", where),
        readFloatingPoint(container, "width", where),
        readFloatingPoint(container, "height", where));
  }

  /** 按弹性面板的读法读一个数：必须是 JSON 浮点数（128.0 可以，128 不行）。 */
  private static double readFloatingPoint(JsonNode node, String field, String where) {
    JsonNode value = node.path(field);
    assertTrue(value.isFloatingPointNumber(), where + "：" + field + " 要写成浮点数，例如 128.0");
    return value.asDouble();
  }
}
