package frc.robot.subsystems;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants;

/** Models motor-shaft turns with an illustrative load until the extension is calibrated. */
public class ElevatorIOSim implements ElevatorIO {
  private static final DCMotor MOTOR = DCMotor.getKrakenX44(1);
  private static final double INERTIA_KG_METERS_SQUARED = 0.001;
  private final DCMotorSim sim = new DCMotorSim(
      LinearSystemId.createDCMotorSystem(MOTOR, INERTIA_KG_METERS_SQUARED, 1.0), MOTOR);

  @Override
  public void updateInputs(Inputs inputs) {
    sim.update(Constants.LOOP_PERIOD_SECONDS);
    inputs.motorRotations = sim.getAngularPositionRotations();
  }

  @Override
  public void setVoltage(double volts) {
    sim.setInputVoltage(volts);
  }
}
