package frc.robot.auto;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import frc.robot.Constants;
import java.io.IOException;
import java.nio.file.AtomicMoveNotSupportedException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * 一条"录下来"的路径：一串 (时间, 底盘左右输出, intake, feed, 飞轮目标转速) 采样点。
 *
 * <p>回放时按时间线性插值，直接把这些输出再喂给电机。
 * 因为录的是<b>当时真正下发的输出</b>，所以不需要任何标定（减速比、轮径都不用管）。
 *
 * <p>代价是开环：电量、地面、轮胎磨损变了，轨迹就会偏。同一天、同一块电池最准。
 *
 * <p>飞轮存的不是占空比，而是<b>目标转速</b>（rps）：回放时仍然走速度环，
 * 并且送球前会再等一次"到速"（见 {@link RecordedReplayPlayer}），所以电池弱也不会把球打软。
 */
public final class RecordedPath {

  /** 单帧：t 秒时各机构的目标输出。 */
  public record Sample(
      double leftOutput,
      double rightOutput,
      double intakeDuty,
      double feedDuty,
      double shooterRps) {}

  private static final String FILE_NAME_FORMAT = "auto_recording_%d.csv";
  private static final String HEADER = "t,left,right,intake,feed,shooter";

  private final double[] m_times;
  private final double[] m_left;
  private final double[] m_right;
  private final double[] m_intake;
  private final double[] m_feed;
  private final double[] m_shooter;

  private RecordedPath(
      double[] times,
      double[] left,
      double[] right,
      double[] intake,
      double[] feed,
      double[] shooter) {
    m_times = times;
    m_left = left;
    m_right = right;
    m_intake = intake;
    m_feed = feed;
    m_shooter = shooter;
  }

  public static RecordedPath fromFrames(List<double[]> frames) {
    int n = frames.size();
    double[] t = new double[n];
    double[] l = new double[n];
    double[] r = new double[n];
    double[] in = new double[n];
    double[] fd = new double[n];
    double[] sh = new double[n];
    for (int i = 0; i < n; i++) {
      double[] f = frames.get(i);
      t[i] = f[0];
      l[i] = f[1];
      r[i] = f[2];
      // 老格式只有 3 列，机构部分补 0
      in[i] = f.length > 3 ? f[3] : 0.0;
      fd[i] = f.length > 4 ? f[4] : 0.0;
      sh[i] = f.length > 5 ? f[5] : 0.0;
    }
    return new RecordedPath(t, l, r, in, fd, sh);
  }

  public int size() {
    return m_times.length;
  }

  public double getTotalTime() {
    return m_times.length == 0 ? 0.0 : m_times[m_times.length - 1];
  }

  /** 取 t 时刻的输出；两端之外保持首尾帧，中间线性插值。 */
  public Sample sampleAt(double t) {
    int n = m_times.length;
    if (n == 0) {
      return new Sample(0.0, 0.0, 0.0, 0.0, 0.0);
    }
    if (t <= m_times[0]) {
      return new Sample(m_left[0], m_right[0], m_intake[0], m_feed[0], m_shooter[0]);
    }
    if (t >= m_times[n - 1]) {
      int last = n - 1;
      return new Sample(m_left[last], m_right[last], m_intake[last], m_feed[last], m_shooter[last]);
    }

    // 二分找 t 落在哪两帧之间
    int lo = 0;
    int hi = n - 1;
    while (lo + 1 < hi) {
      int mid = (lo + hi) >>> 1;
      if (m_times[mid] <= t) {
        lo = mid;
      } else {
        hi = mid;
      }
    }

    double span = m_times[hi] - m_times[lo];
    double a = span < 1e-9 ? 0.0 : (t - m_times[lo]) / span;
    return new Sample(
        lerp(m_left[lo], m_left[hi], a),
        lerp(m_right[lo], m_right[hi], a),
        lerp(m_intake[lo], m_intake[hi], a),
        lerp(m_feed[lo], m_feed[hi], a),
        lerp(m_shooter[lo], m_shooter[hi], a));
  }

  private static double lerp(double a, double b, double alpha) {
    return a + (b - a) * alpha;
  }

  // ------------------------------------------------------------------
  // 读写
  // ------------------------------------------------------------------

  /** 录制时的写入位置：roboRIO 上是 /home/lvuser/auto_recording_<槽位>.csv。 */
  public static Path writePath(int slot) {
    return Filesystem.getOperatingDirectory().toPath().resolve(fileName(slot));
  }

  /** 放在部署目录里的版本（随代码一起下发，优先级更高，方便进 git）。 */
  public static Path deployPath(int slot) {
    return Filesystem.getDeployDirectory().toPath().resolve(fileName(slot));
  }

  /** 三个槽位分别对应 auto_recording_1/2/3.csv。 */
  private static String fileName(int slot) {
    return String.format(Locale.US, FILE_NAME_FORMAT, slot);
  }

  /**
   * 优先读 deploy 里的（提交进仓库的那份），没有再读机器人上录的那份。
   *
   * <p>返回 null 表示这个槽位没有可用的路径：两边都没有文件、读不出来、或者文件里一帧都没有。
   */
  public static RecordedPath loadDefault(int slot) {
    return loadDefault(deployPath(slot), writePath(slot));
  }

  /** {@link #loadDefault(int)} 的本体，文件路径直接给进来，方便单测。 */
  public static RecordedPath loadDefault(Path deployFile, Path recordedFile) {
    RecordedPath deployed = tryLoad(deployFile);
    return deployed != null ? deployed : tryLoad(recordedFile);
  }

  /** 文件不存在、读不出来、或者一帧都没有，都返回 null。 */
  private static RecordedPath tryLoad(Path file) {
    if (!Files.exists(file)) {
      return null;
    }
    try {
      RecordedPath path = load(file);
      // deploy 里那份可能只是个空壳，读不出帧就当没有，让调用方接着找下一处
      return path.size() == 0 ? null : path;
    } catch (IOException e) {
      DriverStation.reportError("读取录制路径失败 (" + file + "): " + e.getMessage(), false);
      return null;
    }
  }

  public static RecordedPath load(Path file) throws IOException {
    List<double[]> frames = new ArrayList<>();
    double firstTimestamp = Double.NaN;
    double lastTimestamp = Double.NaN;
    for (String raw : Files.readAllLines(file)) {
      String line = raw.trim();
      if (line.isEmpty() || line.startsWith("#") || line.startsWith(HEADER)) {
        continue;
      }
      String[] parts = line.split(",");
      if (parts.length < 3) {
        continue;
      }
      try {
        double[] f = new double[6];
        for (int i = 0; i < 6; i++) {
          f[i] = i < parts.length ? Double.parseDouble(parts[i].trim()) : 0.0;
        }
        // 录制文件是不可信输入：NaN / 无穷大、越界的电机输出、反向或超速的飞轮目标、
        // 以及倒流 / 重复的时间戳都按坏行跳过，不能让它们进入插值或电机请求。
        if (!isValidLoadedFrame(f)) {
          continue;
        }
        if (!Double.isNaN(lastTimestamp) && f[0] <= lastTimestamp) {
          continue;
        }
        if (Double.isNaN(firstTimestamp)) {
          firstTimestamp = f[0];
        }
        lastTimestamp = f[0];
        // 以第一帧为零点，避免损坏文件把首个电机输出保持到很远的未来时刻。
        f[0] -= firstTimestamp;
        frames.add(f);
      } catch (NumberFormatException e) {
        // 单行坏了就跳过，不要因为一行脏数据整条路径作废
      }
    }
    return fromFrames(frames);
  }

  /** 读盘时的逐列范围检查；缺少的列此前已补 0。 */
  private static boolean isValidLoadedFrame(double[] f) {
    for (double value : f) {
      if (!Double.isFinite(value)) {
        return false;
      }
    }
    if (f[0] < 0.0) {
      return false;
    }
    // 底盘占空比 [-1, 1]；intake / feed 允许负值（吐球反转），同样限制在 [-1, 1]。
    for (int i = 1; i <= 4; i++) {
      if (f[i] < -1.0 || f[i] > 1.0) {
        return false;
      }
    }
    // 飞轮目标只允许 [0, kShooterMaxRps]；负转速不是录制器会产生的值，不能回放成反转。
    return f[5] >= 0.0 && f[5] <= Constants.Dumper.kShooterMaxRps;
  }

  public void save(Path file) throws IOException {
    StringBuilder sb = new StringBuilder(HEADER).append('\n');
    for (int i = 0; i < m_times.length; i++) {
      // 必须用 Locale.US：某些系统区域设置会把小数点写成逗号，CSV 就废了
      sb.append(
          String.format(
              Locale.US,
              "%.4f,%.5f,%.5f,%.5f,%.5f,%.3f%n",
              m_times[i],
              m_left[i],
              m_right[i],
              m_intake[i],
              m_feed[i],
              m_shooter[i]));
    }

    // 先写临时文件、再原子替换：写到一半断电，坏的只是临时文件，
    // 上一次录好的那条不会变成半截
    Path tmp = file.resolveSibling(file.getFileName() + ".tmp");
    Files.writeString(tmp, sb.toString());
    try {
      Files.move(tmp, file, StandardCopyOption.REPLACE_EXISTING, StandardCopyOption.ATOMIC_MOVE);
    } catch (AtomicMoveNotSupportedException e) {
      // 个别文件系统不支持原子替换，退回普通覆盖
      Files.move(tmp, file, StandardCopyOption.REPLACE_EXISTING);
    }
  }
}
