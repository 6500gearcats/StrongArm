package frc.robot.subsystems;

/** Motor-shaft feedback and voltage output for the telescoping arm extension. */
public interface ElevatorIO extends AutoCloseable {
  class Inputs {
    public double motorRotations = Double.NaN;
  }

  void updateInputs(Inputs inputs);

  void setVoltage(double volts);

  @Override
  default void close() {}
}
