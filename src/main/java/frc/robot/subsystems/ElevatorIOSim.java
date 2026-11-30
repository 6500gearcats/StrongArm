package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import frc.robot.Constants.ElevatorConfig;

/** Models the extension motor and its two mechanical stops. */
public class ElevatorIOSim extends KrakenIOSim implements ElevatorIO {
  @Override
  public void updateInputs(Inputs inputs) {
    super.updateInputs(inputs);
    double bounded = MathUtil.clamp(inputs.motorRotations,
        ElevatorConfig.RETRACTED_ROTATIONS, ElevatorConfig.EXTENDED_ROTATIONS);
    if (inputs.motorRotations != bounded) {
      sim.setState(Units.rotationsToRadians(bounded), 0);
      inputs.motorRotations = bounded;
    }
  }
}
