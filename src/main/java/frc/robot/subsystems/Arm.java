
package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.MutVoltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.Constants.ArmControl;
import frc.robot.Constants.ArmHardware;
import frc.robot.Constants.ArmSimulation;
import java.util.function.DoubleSupplier;

/**
 * The robot's only subsystem: manual control, shared output checks, and
 * characterization.
 */
public class Arm extends SubsystemBase implements AutoCloseable {
  private final ArmIO io;
  private final ArmIO.Inputs inputs = new ArmIO.Inputs();
  private final double minAngleRadians;
  private final double maxAngleRadians;
  private final SysIdRoutine sysId;
  private final SysIdRoutineLog.MotorLog sysIdMotorLog;
  private final MutVoltage loggedVoltage = Volts.mutable(0);
  private final Alert configurationAlert = new Alert("Arm is unconfigured; real output is locked.", AlertType.kWarning);
  private final Alert feedbackAlert = new Alert(
      "Arm feedback is invalid, disconnected, or stale; output stopped.", AlertType.kError);
  private final Mechanism2d mechanism = new Mechanism2d(1.5, 1.5);
  private final MechanismLigament2d drawing = mechanism
      .getRoot("Pivot", 0.75, 0.75)
      .append(new MechanismLigament2d("Arm", ArmSimulation.LENGTH_METERS, 0));
  private double requestedVolts;
  private boolean outputBlocked;

  public Arm() {
    this(
        RobotBase.isReal() ? new ArmIOTalonFX() : new ArmIOSim(),
        RobotBase.isReal() ? ArmHardware.MIN_ANGLE_RADIANS : ArmSimulation.MIN_ANGLE_RADIANS,
        RobotBase.isReal() ? ArmHardware.MAX_ANGLE_RADIANS : ArmSimulation.MAX_ANGLE_RADIANS);
  }

  /**
   * Injection keeps tests and the physics model on the same behavior and output
   * checks.
   */
  public Arm(ArmIO io, double minAngleRadians, double maxAngleRadians) {
    this.io = io;
    this.minAngleRadians = minAngleRadians;
    this.maxAngleRadians = maxAngleRadians;
    sysId = new SysIdRoutine(
        new SysIdRoutine.Config(
            Volts.of(ArmControl.SYSID_RAMP_VOLTS_PER_SECOND).per(Second),
            Volts.of(ArmControl.SYSID_STEP_VOLTS),
            Seconds.of(ArmControl.SYSID_TIMEOUT_SECONDS)),
        new SysIdRoutine.Mechanism(
            volts -> setVoltage(volts.in(Volts)),
            this::logMeasurements,
            this,
            "arm"));
    sysIdMotorLog = sysId.motor("arm-motor");
    SmartDashboard.putData("Arm/Mechanism", mechanism);
    setDefaultCommand(run(this::stop).withName("Arm Idle"));
    stop();
  }

  private void logMeasurements(SysIdRoutineLog log) {
    if (isControlEnabled() && !outputBlocked) {
      // WPILib's angularPosition/angularVelocity helpers convert to rotations. Use
      // value() so
      // the exported gains use radians, matching the later ArmFeedforward lesson.
      sysIdMotorLog
          .voltage(loggedVoltage.mut_replace(inputs.appliedVolts, Volts))
          .value("position", inputs.angleRadians, Radians.name())
          .value("velocity", inputs.velocityRadiansPerSecond, RadiansPerSecond.name());
    }
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    // Stop here too: a sensor fault or mode change must not depend on a command
    // executing.
    if (!isControlEnabled() || directionBlocked(requestedVolts)) {
      if (requestedVolts != 0) {
        outputBlocked = true;
      }
      stop();
    }
    configurationAlert.setText(inputs.configurationStatus);
    configurationAlert.set(!inputs.configured || !validLimits());
    feedbackAlert.set(inputs.configured && !validFeedback());

    SmartDashboard.putNumber("Arm/AngleDegrees", Math.toDegrees(inputs.angleRadians));
    SmartDashboard.putNumber(
        "Arm/VelocityDegreesPerSecond", Math.toDegrees(inputs.velocityRadiansPerSecond));
    SmartDashboard.putNumber("Arm/AppliedVolts", inputs.appliedVolts);
    SmartDashboard.putNumber("Arm/RequestedVolts", requestedVolts);
    SmartDashboard.putNumber("Arm/CurrentAmps", inputs.currentAmps);
    SmartDashboard.putBoolean("Arm/Connected", inputs.connected);
    SmartDashboard.putBoolean("Arm/Configured", inputs.configured && validLimits());
    SmartDashboard.putBoolean("Arm/FeedbackValid", validFeedback());
    SmartDashboard.putBoolean("Arm/ControlEnabled", isControlEnabled());
    SmartDashboard.putBoolean("Arm/OutputBlocked", outputBlocked);
    SmartDashboard.putString("Arm/ConfigurationStatus", inputs.configurationStatus);
    SmartDashboard.putNumber("Arm/EncoderRotation", inputs.encoderRotations);
    if (Double.isFinite(inputs.angleRadians)) {
      drawing.setAngle(Math.toDegrees(inputs.angleRadians));
    }
  }

  private boolean validLimits() {
    return Double.isFinite(minAngleRadians)
        && Double.isFinite(maxAngleRadians)
        && minAngleRadians < maxAngleRadians;
  }

  private boolean validFeedback() {
    return inputs.connected
        && Double.isFinite(inputs.angleRadians)
        && Double.isFinite(inputs.velocityRadiansPerSecond)
        && Double.isFinite(inputs.appliedVolts)
        && Double.isFinite(inputs.currentAmps)
        && Double.isFinite(inputs.feedbackAgeSeconds)
        && inputs.feedbackAgeSeconds >= 0
        && inputs.feedbackAgeSeconds <= ArmControl.MAX_FEEDBACK_AGE_SECONDS;
  }

  private boolean isControlEnabled() {
    return DriverStation.isTeleopEnabled()
        && inputs.configured
        && validLimits()
        && validFeedback();
  }

  private boolean directionBlocked(double volts) {
    return (volts > 0 && inputs.angleRadians >= maxAngleRadians)
        || (volts < 0 && inputs.angleRadians <= minAngleRadians);
  }

  private void setVoltage(double volts) {
    if (!Double.isFinite(volts)
        || (volts != 0 && (!isControlEnabled() || directionBlocked(volts)))) {
      outputBlocked = true;
      stop();
      return;
    }
    requestedVolts = MathUtil.clamp(volts, -ArmControl.MAX_OUTPUT_VOLTS, ArmControl.MAX_OUTPUT_VOLTS);
    io.setVoltage(requestedVolts);
  }

  public void stop() {
    requestedVolts = 0;
    io.setVoltage(0);
  }

  /**
   * Stick demand is normalized to [-1, 1]; this command never applies position
   * holding.
   */
  public Command manual(DoubleSupplier demand) {
    SmartDashboard.putNumber("Arm/ManualDemand",
        MathUtil.clamp(demand.getAsDouble(), -1, 1) * ArmControl.MANUAL_MAX_VOLTS);
    return runEnd(
        () -> setVoltage(
            MathUtil.clamp(demand.getAsDouble(), -1, 1) * ArmControl.MANUAL_MAX_VOLTS),
        this::stop)
        .beforeStarting(() -> outputBlocked = false)
        .withName("Manual Arm");
  }

  public Command sysIdQuasistatic(Direction direction) {
    return guardSysId(sysId.quasistatic(direction), direction);
  }

  public Command sysIdDynamic(Direction direction) {
    return guardSysId(sysId.dynamic(direction), direction);
  }

  private Command guardSysId(Command command, Direction direction) {
    double sign = direction == Direction.kForward ? 1 : -1;
    return command
        .beforeStarting(() -> outputBlocked = false)
        .until(() -> outputBlocked || !isControlEnabled() || directionBlocked(sign))
        .finallyDo(this::stop)
        .onlyIf(() -> isControlEnabled() && !directionBlocked(sign));
  }

  @Override
  public void close() {
    stop();
    CommandScheduler.getInstance().unregisterSubsystem(this);
    io.close();
    configurationAlert.close();
    feedbackAlert.close();
    mechanism.close();
  }
}
