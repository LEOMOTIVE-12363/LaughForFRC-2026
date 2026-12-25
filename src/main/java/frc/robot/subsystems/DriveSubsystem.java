package frc.robot.subsystems;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import java.util.function.DoubleSupplier;

/**
 * 六轮差速底盘：左右各一颗 Kraken X60。
 *
 * <p>手动用开环占空比；自动用 TalonFX <b>内置</b>编码器做距离/角度闭环，
 * 不需要额外加编码器，但需要把 {@link Constants.Drive} 里的减速比和轮径填对。
 */
public class DriveSubsystem extends SubsystemBase {

  private final TalonFX m_left = new TalonFX(Constants.Drive.kLeftMotorId);
  private final TalonFX m_right = new TalonFX(Constants.Drive.kRightMotorId);

  // 复用控制请求对象，避免每 20ms 分配新对象（GC 对 20ms 周期很敏感）
  private final DutyCycleOut m_leftOut = new DutyCycleOut(0.0);
  private final DutyCycleOut m_rightOut = new DutyCycleOut(0.0);

  // 最近一次实际下发的输出（-1~1），录制自动路径时按这个存
  private double m_lastLeftOutput = 0.0;
  private double m_lastRightOutput = 0.0;

  /**
   * 换头：驾驶方向翻转。
   *
   * <p>翻过来之后，"往前推"变成机器人向车尾方向走；但右转仍然是车体顺时针转，所以只反转
   * 前进分量、不反转转向分量。这样驾驶员站到车的另一头后，右推摇杆仍然是向自己的右侧转。
   * 只影响手动 arcadeDrive，不影响自动。
   */
  private boolean m_driveFlipped = false;

  // 自动用的左右位置环，输出是占空比（-1~1）
  private final PIDController m_leftPid =
      new PIDController(Constants.Drive.kAutoKp, Constants.Drive.kAutoKi, Constants.Drive.kAutoKd);
  private final PIDController m_rightPid =
      new PIDController(Constants.Drive.kAutoKp, Constants.Drive.kAutoKi, Constants.Drive.kAutoKd);

  /** 减速比还是占位值时提醒过一次了，不再重复刷屏。 */
  private boolean m_warnedDriveUncalibrated = false;

  private final DoublePublisher m_leftPub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Drive/LeftMeters").publish();
  private final DoublePublisher m_rightPub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Drive/RightMeters").publish();
  private final BooleanPublisher m_flippedPub =
      NetworkTableInstance.getDefault().getBooleanTopic("/Drive/Flipped").publish();

  // 电机故障诊断：请求输出 / 电压 / 电流 / CAN 连接（判别表见 README 第 8 节）
  private final DoublePublisher m_leftOutputPub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Drive/LeftOutput").publish();
  private final DoublePublisher m_rightOutputPub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Drive/RightOutput").publish();
  private final DoublePublisher m_leftVoltagePub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Drive/LeftVoltage").publish();
  private final DoublePublisher m_rightVoltagePub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Drive/RightVoltage").publish();
  private final DoublePublisher m_leftSupplyPub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Drive/LeftSupplyCurrent").publish();
  private final DoublePublisher m_rightSupplyPub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Drive/RightSupplyCurrent").publish();
  private final DoublePublisher m_leftStatorPub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Drive/LeftStatorCurrent").publish();
  private final DoublePublisher m_rightStatorPub =
      NetworkTableInstance.getDefault().getDoubleTopic("/Drive/RightStatorCurrent").publish();
  private final BooleanPublisher m_leftConnectedPub =
      NetworkTableInstance.getDefault().getBooleanTopic("/Drive/LeftConnected").publish();
  private final BooleanPublisher m_rightConnectedPub =
      NetworkTableInstance.getDefault().getBooleanTopic("/Drive/RightConnected").publish();

  public DriveSubsystem() {
    checkConfig(
        "DriveSubsystem 左底盘电机 (CAN " + Constants.Drive.kLeftMotorId + ")",
        m_left.getConfigurator().apply(buildConfig(Constants.Drive.kLeftInverted)));
    checkConfig(
        "DriveSubsystem 右底盘电机 (CAN " + Constants.Drive.kRightMotorId + ")",
        m_right.getConfigurator().apply(buildConfig(Constants.Drive.kRightInverted)));

    // 电流信号默认 4Hz，诊断太迟钝，提到 20Hz（电压默认 100Hz，不用动）
    m_left.getSupplyCurrent().setUpdateFrequency(20);
    m_left.getStatorCurrent().setUpdateFrequency(20);
    m_right.getSupplyCurrent().setUpdateFrequency(20);
    m_right.getStatorCurrent().setUpdateFrequency(20);

    for (PIDController pid : new PIDController[] {m_leftPid, m_rightPid}) {
      pid.setTolerance(Constants.Drive.kAutoToleranceMeters);
      // 限制积分项贡献，避免"走过头之后积分把车拖回来"的振荡
      pid.setIntegratorRange(-0.3, 0.3);
    }

    stop();
  }

  /** 配置下发失败时在 Driver Station 明确报出电机名称和状态码，不吞错。 */
  private static void checkConfig(String motorName, StatusCode status) {
    if (!status.isOK()) {
      DriverStation.reportError(motorName + " 配置下发失败: " + status.getName(), false);
    }
  }

  private TalonFXConfiguration buildConfig(boolean inverted) {
    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.MotorOutput.Inverted =
        inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.CurrentLimits.StatorCurrentLimit = Constants.Drive.kStatorCurrentLimit;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = Constants.Drive.kSupplyCurrentLimit;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    return config;
  }

  // ------------------------------------------------------------------
  // 手动
  // ------------------------------------------------------------------

  /** 已按当前车头方向处理好的驾驶输入：前进 / 右转为正。 */
  record DriveInputs(double forward, double turn) {}

  /**
   * 按车头方向处理前后与转向。换头只反转前后；右转始终为正（顺时针），与驾驶员站在哪一头无关。
   *
   * <p>纯函数，交给 {@code DriveSubsystemTest} 锁住换头后的转向极性。
   */
  static DriveInputs applyDriveDirection(double forward, double turn, boolean flipped) {
    return flipped ? new DriveInputs(-forward, turn) : new DriveInputs(forward, turn);
  }

  /**
   * Arcade 驾驶：一个摇杆控制前后，另一个控制转向。
   *
   * @param forward 向前为正（通常传 -getLeftY()，因为手柄往前推是负数）
   * @param turn 向右转为正
   */
  public void arcadeDrive(double forward, double turn) {
    forward = MathUtil.applyDeadband(forward, Constants.Drive.kDeadband);
    turn = MathUtil.applyDeadband(turn, Constants.Drive.kDeadband);

    DriveInputs inputs = applyDriveDirection(forward, turn, m_driveFlipped);
    forward = inputs.forward();
    turn = inputs.turn();

    if (Constants.Drive.kInvertTurn) {
      turn = -turn;
    }

    if (Constants.Drive.kSquareInputs) {
      forward = Math.copySign(forward * forward, forward);
      turn = Math.copySign(turn * turn, turn);
    }

    double left = forward + turn;
    double right = forward - turn;

    double max = Math.max(Math.abs(left), Math.abs(right));
    if (max > 1.0) {
      left /= max;
      right /= max;
    }

    left *= Constants.Drive.kMaxOutput;
    right *= Constants.Drive.kMaxOutput;

    applyOutputs(left, right);
  }

  public Command arcadeDriveCommand(DoubleSupplier forward, DoubleSupplier turn) {
    return run(() -> arcadeDrive(forward.getAsDouble(), turn.getAsDouble()));
  }

  // ------------------------------------------------------------------
  // 换头（驾驶方向翻转）
  // ------------------------------------------------------------------

  public void toggleDriveDirection() {
    m_driveFlipped = !m_driveFlipped;
    System.out.println("[Drive] 驾驶方向翻转: " + (m_driveFlipped ? "反向" : "正向"));
  }

  public boolean isDriveFlipped() {
    return m_driveFlipped;
  }

  /** 回到正向驾驶。teleop 开始时调用，避免上一局忘了翻回来。 */
  public void resetDriveDirection() {
    m_driveFlipped = false;
  }

  /** 按一次就翻转，不占用子系统，所以不会打断正在跑的命令。 */
  public Command toggleDriveDirectionCommand() {
    return Commands.runOnce(this::toggleDriveDirection).withName("ToggleDriveDirection");
  }

  // ------------------------------------------------------------------
  // 底层输出（自动重放和录制都从这里过）
  // ------------------------------------------------------------------

  private void applyOutputs(double left, double right) {
    m_lastLeftOutput = left;
    m_lastRightOutput = right;
    m_left.setControl(m_leftOut.withOutput(left));
    m_right.setControl(m_rightOut.withOutput(right));
  }

  /** 直接给左右占空比，不做任何处理。给路径重放用。 */
  public void setRawOutputs(double left, double right) {
    applyOutputs(left, right);
  }

  public double getLeftOutput() {
    return m_lastLeftOutput;
  }

  public double getRightOutput() {
    return m_lastRightOutput;
  }

  public void stop() {
    applyOutputs(0.0, 0.0);
  }

  // ------------------------------------------------------------------
  // 自动：距离 / 角度
  // ------------------------------------------------------------------

  public void resetEncoders() {
    m_left.setPosition(0.0);
    m_right.setPosition(0.0);
  }

  public double getLeftPositionMeters() {
    return motorRotationsToMeters(m_left.getPosition().getValueAsDouble());
  }

  public double getRightPositionMeters() {
    return motorRotationsToMeters(m_right.getPosition().getValueAsDouble());
  }

  public double getAverageDistanceMeters() {
    return (getLeftPositionMeters() + getRightPositionMeters()) / 2.0;
  }

  private double motorRotationsToMeters(double rotations) {
    return rotations / Constants.Drive.kDriveGearRatio * Constants.Drive.kWheelCircumferenceMeters;
  }

  private double getLeftVelocityMps() {
    return motorRotationsToMeters(m_left.getVelocity().getValueAsDouble());
  }

  private double getRightVelocityMps() {
    return motorRotationsToMeters(m_right.getVelocity().getValueAsDouble());
  }

  private void updatePositionLoop() {
    double left = m_leftPid.calculate(getLeftPositionMeters());
    double right = m_rightPid.calculate(getRightPositionMeters());
    left = MathUtil.clamp(left, -Constants.Drive.kAutoMaxOutput, Constants.Drive.kAutoMaxOutput);
    right = MathUtil.clamp(right, -Constants.Drive.kAutoMaxOutput, Constants.Drive.kAutoMaxOutput);

    applyOutputs(left, right);
  }

  /** 两侧都在容差内，而且速度已经降下来（否则会在目标点附近来回蹭）。 */
  public boolean atPositionSetpoint() {
    return m_leftPid.atSetpoint()
        && m_rightPid.atSetpoint()
        && Math.abs(getLeftVelocityMps()) < Constants.Drive.kAutoSettleVelocity
        && Math.abs(getRightVelocityMps()) < Constants.Drive.kAutoSettleVelocity;
  }

  /**
   * {@code kDriveGearRatio} 还是占位值 1.0 时，在 Driver Station 报一次警告。
   *
   * <p>距离和角度闭环都靠它换算，没标定的话自动只会走实际距离的 1/N。
   * 只报一次，不刷屏；标定方法见 README 第 6 节。
   */
  private void warnIfDriveUncalibrated() {
    if (!m_warnedDriveUncalibrated && Constants.Drive.kDriveGearRatio == 1.0) {
      m_warnedDriveUncalibrated = true;
      DriverStation.reportWarning(
          "Constants.Drive.kDriveGearRatio 还是 1.0（未标定）：距离 / 角度类自动走不准。"
              + "标定方法见 README 第 6 节；不想标定就用 Recorded (D-pad)。",
          false);
    }
  }

  /**
   * 原地转向时每侧轮子要走的弧长（米）：弧长 = 半轮距 × 转角。
   *
   * <p>单独抽出来是为了能单测。{@code invertTurn} 对应 {@link Constants.Drive#kInvertTurn}：
   * 手动转向被它镜像过，自动转向也要跟着镜像，两边才一致。
   */
  static double turnArcMeters(double degrees, double trackWidthMeters, boolean invertTurn) {
    double arc = Math.toRadians(degrees) * trackWidthMeters / 2.0;
    return invertTurn ? -arc : arc;
  }

  /**
   * 直线行驶指定距离（米）。正值前进，负值后退。
   *
   * <p>用左右两侧独立的位置环，所以走偏了不会自我修正——六轮差速本来就会因为
   * 轮子打滑而跑偏。要做直线纠偏，需要加陀螺仪做航向闭环。
   *
   * <p>超过 {@code kAutoMoveTimeoutSec} 还没到点（被挡住、打滑）就停下结束，
   * 让后面的动作接着跑，不让整段自动挂死。
   */
  public Command driveDistance(double meters) {
    return Commands.sequence(
            Commands.runOnce(
                () -> {
                  warnIfDriveUncalibrated();
                  resetEncoders();
                  m_leftPid.reset();
                  m_rightPid.reset();
                  m_leftPid.setSetpoint(meters);
                  m_rightPid.setSetpoint(meters);
                },
                this),
            Commands.run(this::updatePositionLoop, this)
                .until(this::atPositionSetpoint)
                .withTimeout(Constants.Drive.kAutoMoveTimeoutSec))
        .finallyDo(this::stop)
        .withName("DriveDistance(" + meters + "m)");
  }

  /**
   * 原地转向指定角度。正值向右转（顺时针），单位是度。
   *
   * <p>原理：左右轮走相反方向的等长圆弧，弧长 = 半轮距 × 转角。
   * 所以这里不需要陀螺仪，但需要 {@code kTrackWidthMeters} 填对，
   * 而且地面打滑会让实际角度偏小——这是"雏形"级别的精度，够调试用。
   * 手动转向开了 {@code kInvertTurn} 的话，这里也会跟着镜像，两边方向保持一致。
   * 同样有 {@code kAutoMoveTimeoutSec} 的超时兜底。
   */
  public Command turnInPlace(double degrees) {
    double arcMeters =
        turnArcMeters(degrees, Constants.Drive.kTrackWidthMeters, Constants.Drive.kInvertTurn);
    return Commands.sequence(
            Commands.runOnce(
                () -> {
                  warnIfDriveUncalibrated();
                  resetEncoders();
                  m_leftPid.reset();
                  m_rightPid.reset();
                  // 左轮 +arc、右轮 -arc；arc 已经带上了 kInvertTurn 的镜像
                  m_leftPid.setSetpoint(arcMeters);
                  m_rightPid.setSetpoint(-arcMeters);
                },
                this),
            Commands.run(this::updatePositionLoop, this)
                .until(this::atPositionSetpoint)
                .withTimeout(Constants.Drive.kAutoMoveTimeoutSec))
        .finallyDo(this::stop)
        .withName("TurnInPlace(" + degrees + "deg)");
  }

  @Override
  public void periodic() {
    m_leftPub.set(getLeftPositionMeters());
    m_rightPub.set(getRightPositionMeters());
    m_flippedPub.set(m_driveFlipped);

    m_leftOutputPub.set(m_lastLeftOutput);
    m_rightOutputPub.set(m_lastRightOutput);
    m_leftVoltagePub.set(m_left.getMotorVoltage().getValueAsDouble());
    m_rightVoltagePub.set(m_right.getMotorVoltage().getValueAsDouble());
    m_leftSupplyPub.set(m_left.getSupplyCurrent().getValueAsDouble());
    m_rightSupplyPub.set(m_right.getSupplyCurrent().getValueAsDouble());
    m_leftStatorPub.set(m_left.getStatorCurrent().getValueAsDouble());
    m_rightStatorPub.set(m_right.getStatorCurrent().getValueAsDouble());
    m_leftConnectedPub.set(m_left.isConnected());
    m_rightConnectedPub.set(m_right.isConnected());
  }
}
