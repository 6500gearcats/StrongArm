
package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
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
import frc.robot.Constants;
import frc.robot.Constants.ArmControl;
import frc.robot.Constants.ArmHardware;
import frc.robot.Constants.ArmSimulation;
import java.util.function.BooleanSupplier;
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
  private final PIDController positionController;
  private final ArmFeedforward positionFeedforward;
  private final TrapezoidProfile positionProfile = new TrapezoidProfile(
      new TrapezoidProfile.Constraints(
          ArmControl.POSITION_MAX_VELOCITY_RADIANS_PER_SECOND,
          ArmControl.POSITION_MAX_ACCELERATION_RADIANS_PER_SECOND_SQUARED));
  private final Alert configurationAlert = new Alert("Arm is unconfigured; real output is locked.", AlertType.kWarning);
  private final Alert feedbackAlert = new Alert(
      "Arm feedback is invalid, disconnected, or stale; output stopped.", AlertType.kError);
  private final Mechanism2d mechanism = new Mechanism2d(1.5, 1.5);
  private final MechanismLigament2d drawing = mechanism
      .getRoot("Pivot", 0.75, 0.75)
      .append(new MechanismLigament2d("Arm", ArmSimulation.LENGTH_METERS, 0));
  private double requestedVolts;
  private boolean outputBlocked;
  private double targetAngleRadians = Double.NaN;
  private TrapezoidProfile.State positionSetpoint = new TrapezoidProfile.State();
  private boolean upWasPressed;
  private boolean downWasPressed;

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
    if (io instanceof ArmIOSim) {
      // The illustrative physics model has different dynamics from the characterized arm.
      positionController = new PIDController(
          ArmSimulation.POSITION_KP, ArmSimulation.POSITION_KI, 0, Constants.LOOP_PERIOD_SECONDS);
      positionController.setIntegratorRange(
          -ArmControl.POSITION_HOLD_MAX_VOLTS, ArmControl.POSITION_HOLD_MAX_VOLTS);
      positionFeedforward = null;
    } else {
      positionController = new PIDController(
          ArmControl.POSITION_KP, 0, ArmControl.POSITION_KD, Constants.LOOP_PERIOD_SECONDS);
      positionFeedforward = new ArmFeedforward(
          ArmControl.POSITION_KS, ArmControl.POSITION_KG, ArmControl.POSITION_KV,
          ArmControl.POSITION_KA, Constants.LOOP_PERIOD_SECONDS);
    }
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
    SmartDashboard.putBoolean("Arm/PositionHoldAvailable", positionHoldAvailable());
    SmartDashboard.putNumber("Arm/TargetDegrees", Math.toDegrees(targetAngleRadians));
    SmartDashboard.putNumber("Arm/PositionSetpointDegrees", Double.isNaN(targetAngleRadians)
        ? Double.NaN : Math.toDegrees(positionSetpoint.position));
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

  /** Open-loop joystick control for callers without position buttons. */
  public Command manual(DoubleSupplier demand) {
    return manual(demand, () -> false, () -> false);
  }

  /** A face button tap adjusts the target. Joystick motion takes over from position hold. */
  public Command manual(DoubleSupplier demand, BooleanSupplier up, BooleanSupplier down) {
    return runEnd(
        () -> runManual(demand.getAsDouble(), up.getAsBoolean(), down.getAsBoolean()),
        () -> {
          clearPositionTarget();
          stop();
        })
        .beforeStarting(() -> {
          outputBlocked = false;
          upWasPressed = false;
          downWasPressed = false;
        })
        .withName("Manual Arm");
  }

  private boolean positionHoldAvailable() {
    // The CANcoder is initialized from a signed absolute angle. A hold target must
    // stay within verified limits on that same side of the encoder discontinuity.
    return isControlEnabled() && minAngleRadians > -Math.PI && maxAngleRadians < Math.PI;
  }

  private void runManual(double demand, boolean up, boolean down) {
    boolean nudgeUp = up && !upWasPressed && !down;
    boolean nudgeDown = down && !downWasPressed && !up;
    upWasPressed = up;
    downWasPressed = down;

    double manualVolts = MathUtil.clamp(demand, -1, 1) * ArmControl.MANUAL_MAX_VOLTS;
    SmartDashboard.putNumber("Arm/ManualDemand", manualVolts);
    if (manualVolts != 0) {
      clearPositionTarget();
      setVoltage(manualVolts);
      return;
    }
    if (!positionHoldAvailable()) {
      clearPositionTarget();
      stop();
      return;
    }

    if (nudgeUp || nudgeDown) {
      if (Double.isNaN(targetAngleRadians)) {
        if (inputs.angleRadians < minAngleRadians || inputs.angleRadians > maxAngleRadians) {
          stop();
          return;
        }
        targetAngleRadians = inputs.angleRadians;
        positionSetpoint = new TrapezoidProfile.State(inputs.angleRadians, 0);
      }
      double step = nudgeUp ? ArmControl.POSITION_NUDGE_RADIANS : -ArmControl.POSITION_NUDGE_RADIANS;
      targetAngleRadians = MathUtil.clamp(targetAngleRadians + step, minAngleRadians, maxAngleRadians);
    }

    if (Double.isNaN(targetAngleRadians)) {
      stop();
      return;
    }

    var next = positionProfile.calculate(Constants.LOOP_PERIOD_SECONDS, positionSetpoint,
        new TrapezoidProfile.State(targetAngleRadians, 0));
    double volts = positionController.calculate(inputs.angleRadians, next.position);
    if (positionFeedforward != null) {
      volts += positionFeedforward.calculateWithVelocities(
          positionSetpoint.position + ArmControl.GRAVITY_ANGLE_OFFSET_RADIANS,
          positionSetpoint.velocity, next.velocity);
    } else if (directionBlocked(volts)) {
      positionController.reset();
    }
    positionSetpoint = next;
    setVoltage(MathUtil.clamp(volts,
        -ArmControl.POSITION_HOLD_MAX_VOLTS, ArmControl.POSITION_HOLD_MAX_VOLTS));
  }

  private void clearPositionTarget() {
    if (!Double.isNaN(targetAngleRadians)) {
      targetAngleRadians = Double.NaN;
      positionController.reset();
    }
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
