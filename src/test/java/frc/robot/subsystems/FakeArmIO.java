package frc.robot.subsystems;

/** A controllable sensor snapshot; it deliberately distinguishes requested and measured voltage. */
public class FakeArmIO implements ArmIO {
  public double angle;
  public double velocity;
  public double measuredVolts = 0.75;
  public double age;
  public double output;
  public boolean configured = true;
  public boolean connected = true;

  @Override
  public void updateInputs(Inputs inputs) {
    inputs.angleRadians = angle;
    inputs.velocityRadiansPerSecond = velocity;
    inputs.appliedVolts = measuredVolts;
    inputs.currentAmps = 1.0;
    inputs.feedbackAgeSeconds = age;
    inputs.configured = configured;
    inputs.connected = connected;
    inputs.configurationStatus = "Test configuration";
  }

  @Override
  public void setVoltage(double volts) {
    output = volts;
  }
}
