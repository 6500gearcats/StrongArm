package frc.robot.subsystems;

/** The small boundary between arm behavior and either real hardware or a physics model. */
public interface ArmIO extends AutoCloseable {
  /** Gains use radians and volts. Profile limits use radians per second and per second squared. */
  record TuningSettings(double kP, double kD, double kG, double kV,
      double maxVelocity, double maxAcceleration) {}

  boolean configureTuning(TuningSettings settings);

  boolean restoreNormalProfile();

  class Inputs {
    public double angleRadians;
    public double encoderRotations;
    public double velocityRadiansPerSecond;
    public double positionSetpointRadians = Double.NaN;
    public double positionSetpointVelocityRadiansPerSecond = Double.NaN;
    public double appliedVolts;
    public double currentAmps;
    public double feedbackAgeSeconds = Double.POSITIVE_INFINITY;
    public boolean connected;
    public boolean configured;
    public String configurationStatus = "Arm hardware is not configured";
  }

  void updateInputs(Inputs inputs);

  void setVoltage(double volts);

  /** Run the position controller toward a joint angle. Returns whether the request was accepted. */
  boolean setPosition(double angleRadians);

  @Override
  default void close() {}
}
