package frc.robot.subsystems;

/** The small boundary between arm behavior and either real hardware or a physics model. */
public interface ArmIO extends AutoCloseable {
  class Inputs {
    public double angleRadians;
    public double encoderRotations;
    public double velocityRadiansPerSecond;
    public double appliedVolts;
    public double currentAmps;
    public double feedbackAgeSeconds = Double.POSITIVE_INFINITY;
    public boolean connected;
    public boolean configured;
    public String configurationStatus = "Arm hardware is not configured";
  }

  void updateInputs(Inputs inputs);

  void setVoltage(double volts);

  @Override
  default void close() {}
}
