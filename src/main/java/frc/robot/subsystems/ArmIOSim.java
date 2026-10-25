package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.Constants;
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
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = Math.abs(model.getCurrentDrawAmps());
    inputs.feedbackAgeSeconds = 0;
    inputs.connected = true;
    inputs.configured = true;
    inputs.configurationStatus = "Simulation: illustrative mechanism settings";
  }

  @Override
  public void setVoltage(double volts) {
    requestedVolts = volts;
  }
}
