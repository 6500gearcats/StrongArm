package frc.robot.subsystems;

/** A controllable sensor snapshot; it deliberately distinguishes requested and measured voltage. */
public class FakeArmIO implements ArmIO {
  public double angle;
  public double velocity;
  public double measuredVolts = 0.75;
  public double age;
  public double output;
  public double positionTarget = Double.NaN;
  public boolean acceptsPosition = true;
  public boolean configured = true;
  public boolean connected = true;

  public TuningSettings tuning;
  public int configurationWrites;
  public boolean acceptsTuning = true;

  @Override
  public boolean configureTuning(TuningSettings settings) {
    configurationWrites++;
    tuning = settings;
    return acceptsTuning;
  }

  @Override
  public boolean restoreNormalProfile() {
    tuning = null;
    return true;
  }

  @Override
  public void updateInputs(Inputs inputs) {
    inputs.angleRadians = angle;
    inputs.velocityRadiansPerSecond = velocity;
    inputs.positionSetpointRadians = positionTarget;
    inputs.positionSetpointVelocityRadiansPerSecond = 0;
    inputs.appliedVolts = measuredVolts;
    inputs.currentAmps = 1.0;
    inputs.feedbackAgeSeconds = age;
    inputs.configured = configured;
    inputs.connected = connected;
    inputs.configurationStatus = "Test configuration";
  }

  @Override
  public void setVoltage(double volts) {
    positionTarget = Double.NaN;
    output = volts;
  }

  @Override
  public boolean setPosition(double angleRadians) {
    if (acceptsPosition) {
      positionTarget = angleRadians;
      output = 0;
    }
    return acceptsPosition;
  }
}
