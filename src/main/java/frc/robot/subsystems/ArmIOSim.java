package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.Constants;
import frc.robot.Constants.ArmControl;
import frc.robot.Constants.ArmSimulation;

/** A gravity-enabled teaching model with no CAN hardware dependency. */
public class ArmIOSim implements ArmIO {
  private final SingleJointedArmSim model =
      new SingleJointedArmSim(
          DCMotor.getKrakenX60(1),
          ArmSimulation.GEAR_REDUCTION,
          SingleJointedArmSim.estimateMOI(
              ArmSimulation.LENGTH_METERS, ArmSimulation.MASS_KILOGRAMS),
          ArmSimulation.LENGTH_METERS,
          ArmSimulation.MIN_ANGLE_RADIANS,
          ArmSimulation.MAX_ANGLE_RADIANS,
          true,
          ArmSimulation.INITIAL_ANGLE_RADIANS);
  private double requestedVolts;
  private final PIDController positionController = new PIDController(
      ArmSimulation.POSITION_KP, ArmSimulation.POSITION_KI, 0, Constants.LOOP_PERIOD_SECONDS);
  private final TrapezoidProfile normalProfile = new TrapezoidProfile(
      new TrapezoidProfile.Constraints(
          ArmControl.POSITION_MAX_VELOCITY_RADIANS_PER_SECOND,
          ArmControl.POSITION_MAX_ACCELERATION_RADIANS_PER_SECOND_SQUARED));
  private TrapezoidProfile positionProfile = normalProfile;
  private TuningSettings tuning;
  private TrapezoidProfile.State positionSetpoint;

  @Override
  public boolean configureTuning(TuningSettings settings) {
    tuning = settings;
    positionProfile = new TrapezoidProfile(new TrapezoidProfile.Constraints(
        settings.maxVelocity(), settings.maxAcceleration()));
    return true;
  }

  @Override
  public boolean restoreNormalProfile() {
    tuning = null;
    positionProfile = normalProfile;
    positionController.reset();
    return true;
  }

  @Override
  public void updateInputs(Inputs inputs) {
    double batteryVolts = Math.max(0, RobotController.getBatteryVoltage());
    double appliedVolts =
        DriverStation.isTeleopEnabled()
            ? MathUtil.clamp(requestedVolts, -batteryVolts, batteryVolts)
            : 0.0;
    model.setInputVoltage(appliedVolts);
    model.update(Constants.LOOP_PERIOD_SECONDS);
    inputs.angleRadians = model.getAngleRads();
    inputs.velocityRadiansPerSecond = model.getVelocityRadPerSec();
    inputs.positionSetpointRadians =
        positionSetpoint == null ? Double.NaN : positionSetpoint.position;
    inputs.positionSetpointVelocityRadiansPerSecond =
        positionSetpoint == null ? Double.NaN : positionSetpoint.velocity;
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = Math.abs(model.getCurrentDrawAmps());
    inputs.feedbackAgeSeconds = 0;
    inputs.connected = true;
    inputs.configured = true;
    inputs.configurationStatus = "Simulation: illustrative mechanism settings";
  }

  @Override
  public void setVoltage(double volts) {
    if (positionSetpoint != null) {
      positionController.reset();
      positionSetpoint = null;
    }
    requestedVolts = volts;
  }

  @Override
  public boolean setPosition(double angleRadians) {
    double measuredAngle = model.getAngleRads();
    if (positionSetpoint == null) {
      positionSetpoint = new TrapezoidProfile.State(measuredAngle, 0);
    }
    positionSetpoint = positionProfile.calculate(Constants.LOOP_PERIOD_SECONDS, positionSetpoint,
        new TrapezoidProfile.State(angleRadians, 0));
    double volts;
    if (tuning == null) {
      volts = positionController.calculate(measuredAngle, positionSetpoint.position);
    } else {
      volts = tuning.kP() * (positionSetpoint.position - measuredAngle)
          + tuning.kD() * (positionSetpoint.velocity - model.getVelocityRadPerSec())
          + tuning.kG() * Math.cos(measuredAngle) + tuning.kV() * positionSetpoint.velocity;
    }
    if ((volts > 0 && measuredAngle >= ArmSimulation.MAX_ANGLE_RADIANS)
        || (volts < 0 && measuredAngle <= ArmSimulation.MIN_ANGLE_RADIANS)) {
      positionController.reset();
      volts = 0;
    }
    requestedVolts = MathUtil.clamp(volts, -ArmControl.MAX_OUTPUT_VOLTS, ArmControl.MAX_OUTPUT_VOLTS);
    return true;
  }
}
