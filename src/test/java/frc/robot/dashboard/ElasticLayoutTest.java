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
 * Elastic 布局文件（{@code src/main/deploy/elastic-layout-1225.json}）的结构校验。
 *
 * <p>Elastic 2026.1.1 读布局时类型卡得很死：控件的 {@code x / y / width / height} 和滑条的
 * {@code min_value / max_value} 必须是 JSON <b>浮点数</b>，写成整数会被当成没有——位置回退成 0、
 * 尺寸回退成一格，控件全叠在左上角，滑条范围变成 -1 ~ 1。文件能解析、能下载都不代表能用，
 * 所以在这里按 Elastic 的读法逐项验。
 */
class ElasticLayoutTest {

  /** Gradle 跑测试时的工作目录就是工程根。 */
  private static final Path kLayoutPath = Path.of("src/main/deploy/elastic-layout-1225.json");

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
          "/Dashboard/Auto/Setpoint/ShooterRps",
          "/Dashboard/Auto/Setpoint/DriveDistanceMeters",
          "/Dashboard/Auto/AStop",
          "/Dashboard/EStop",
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
          "/SmartDashboard/Auto Selector",
          "/SmartDashboard/Auto Drive Direction",
          "/SmartDashboard/Controller Layout");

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
  void widgetsFitWithinTheSixVisibleGridColumns() {
    for (Widget widget : widgets()) {
      Rect rect = readRect(widget.container(), describe(widget));
      assertTrue(
          rect.x() >= 0.0 && rect.x() + rect.width() <= 6 * kGridSize,
          describe(widget) + "：控件右侧超出截图可见的 6 格宽度");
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
    assertHasNumericInput("/Dashboard/Shooter/Setpoint/NormalRps");
    assertTrue(
        widgets().stream()
            .anyMatch(
                w ->
                    "Toggle Switch".equals(w.type())
                        && w.topic().equals("/Dashboard/Shooter/AntiJam")),
        "布局里要有反卡球开关");
  }

  @Test
  void allControlsShareOneMainTab() {
    assertEquals(1, m_root.path("tabs").size());
    assertEquals("Main", m_root.path("tabs").get(0).path("name").asText());
  }

  @Test
  void automaticControlsAreOnTheLayout() {
    assertHasWidget("Toggle Button", "/Dashboard/Auto/AStop");
    assertHasWidget("Toggle Button", "/Dashboard/EStop");
    assertHasWidget("ComboBox Chooser", "/SmartDashboard/Auto Selector");
    assertHasWidget("ComboBox Chooser", "/SmartDashboard/Auto Drive Direction");
    assertHasWidget("ComboBox Chooser", "/SmartDashboard/Controller Layout");
    assertHasWidget("Number Slider", "/Dashboard/Auto/Setpoint/DriveDistanceMeters");
    assertHasNumericInput("/Dashboard/Auto/Setpoint/ShooterRps");
  }

  @Test
  void trenchAutoCalibrationReadoutsAreOnTheLayoutAndReadOnly() throws IOException {
    assertHasWidget("Large Text Display", "/Drive/LeftMeters");
    assertHasWidget("Large Text Display", "/Drive/RightMeters");
    assertHasWidget("Boolean Box", "/Dashboard/Shooter/AtSpeed");

    for (String topic : new String[] {"/Drive/LeftMeters", "/Drive/RightMeters"}) {
      Widget widget =
          widgets().stream()
              .filter(w -> topic.equals(w.topic()))
              .findFirst()
              .orElseThrow(() -> new AssertionError("布局里要有只读里程显示：" + topic));
      JsonNode properties = widget.container().path("properties");
      assertEquals(
          "Large Text Display", widget.type(), topic + "：必须用纯只读 Large Text Display");
      assertEquals("double", properties.path("data_type").asText(), topic + "：里程是 double 类型");
      assertTrue(
          !properties.path("show_submit_button").asBoolean(false),
          topic + "：只读遥测不能开提交按钮（Text Display 按回车会往 NT 回写）");
    }
  }

  @Test
  void deployContainsOnlyCurrentDatedElasticLayout() throws IOException {
    List<String> layouts;
    try (var paths = Files.list(Path.of("src/main/deploy"))) {
      layouts =
          paths
              .map(p -> p.getFileName().toString())
              .filter(name -> name.startsWith("elastic-layout-"))
              .sorted()
              .toList();
    }
    assertEquals(
        List.of("elastic-layout-1225.json"),
        layouts,
        "deploy 里只能保留当前日期命名的布局文件，改名后旧日期文件不能并存");
  }

  @Test
  void autoDriveDistanceSliderUsesTheCalculatedLimit() {
    Widget distance =
        widgets().stream()
            .filter(w -> w.topic().equals("/Dashboard/Auto/Setpoint/DriveDistanceMeters"))
            .findFirst()
            .orElseThrow(() -> new AssertionError("布局里要有自动行驶距离滑条"));
    JsonNode properties = distance.container().path("properties");
    assertEquals(0.0, properties.path("min_value").asDouble());
    assertEquals(1.8, properties.path("max_value").asDouble());
    assertEquals(19, properties.path("divisions").asInt());
  }

  @Test
  void distanceSliderUsesFloatingPointBoundsAndIncludesItsDefault() {
    Widget widget =
        widgets().stream()
            .filter(w -> w.topic().equals("/Dashboard/Auto/Setpoint/DriveDistanceMeters"))
            .findFirst()
            .orElseThrow(() -> new AssertionError("布局里要有自动距离滑条"));
    String where = describe(widget);
    JsonNode properties = widget.container().path("properties");
    assertEquals("double", properties.path("data_type").asText());

    double min = readFloatingPoint(properties, "min_value", where);
    double max = readFloatingPoint(properties, "max_value", where);
    assertTrue(min < max, where + "：min_value 应小于 max_value");

    JsonNode divisionsNode = properties.path("divisions");
    assertTrue(divisionsNode.isIntegralNumber(), where + "：divisions 要写成整数");
    int divisions = divisionsNode.asInt();
    assertTrue(divisions >= 2, where + "：divisions 至少 2 个刻度");

    double step = (max - min) / (divisions - 1);
    assertEquals(0.1, step, 1e-9, where + "：距离步进应是 0.1 m");
    double defaultTick = (Constants.Drive.kAutoDriveDefaultDistanceMeters - min) / step;
    assertEquals(
        Math.rint(defaultTick), defaultTick, 1e-9, where + "：默认距离应正好落在一个刻度上");
  }

  // ------------------------------------------------------------------
  // 工具
  // ------------------------------------------------------------------

  private void assertHasWidget(String type, String topic) {
    assertTrue(
        widgets().stream().anyMatch(w -> type.equals(w.type()) && topic.equals(w.topic())),
        "布局里要有 " + type + "：" + topic);
  }

  private void assertHasNumericInput(String topic) {
    Widget widget =
        widgets().stream()
            .filter(w -> topic.equals(w.topic()))
            .findFirst()
            .orElseThrow(() -> new AssertionError("布局里要有数字输入框：" + topic));
    assertEquals("Text Display", widget.type(), topic + "：数字输入框类型应是 Text Display");
    JsonNode properties = widget.container().path("properties");
    assertEquals("double", properties.path("data_type").asText());
    assertTrue(properties.path("show_submit_button").asBoolean(), topic + "：要显示提交按钮");
  }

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
