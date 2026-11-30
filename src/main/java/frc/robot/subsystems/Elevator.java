package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ElevatorConfig;
import java.util.function.DoubleSupplier;

/** Manual voltage control and rotor telemetry for the arm extension. */
public class Elevator extends SubsystemBase implements AutoCloseable {
  private final ElevatorIO io;
  private final ElevatorIO.Inputs inputs = new ElevatorIO.Inputs();

  public Elevator() {
    this(RobotBase.isReal() ? new ElevatorIOTalonFX() : new ElevatorIOSim());
  }

  public Elevator(ElevatorIO io) {
    this.io = io;
    stop();
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    SmartDashboard.putNumber("Elevator/MotorRotations", inputs.motorRotations);
    double travelFraction = (inputs.motorRotations - ElevatorConfig.RETRACTED_ROTATIONS)
        / (ElevatorConfig.EXTENDED_ROTATIONS - ElevatorConfig.RETRACTED_ROTATIONS);
    SmartDashboard.putNumber("Elevator/ExtensionCm", travelFraction * ElevatorConfig.FULL_EXTENSION_CM);
  }

  /** A signed fraction of full manual voltage, positive to extend. */
  public Command manual(DoubleSupplier demand) {
    return runEnd(() -> setManualVoltage(demand.getAsDouble() * ElevatorConfig.MANUAL_MAX_VOLTS),
        this::stop).withName("Elevator Manual");
  }

  private void setManualVoltage(double volts) {
    double rotations = inputs.motorRotations;
    if (!Double.isFinite(volts) || !Double.isFinite(rotations)
        || (volts < 0 && rotations <= ElevatorConfig.RETRACTED_ROTATIONS)
        || (volts > 0 && rotations >= ElevatorConfig.EXTENDED_ROTATIONS)) {
      stop();
      return;
    }
    io.setVoltage(MathUtil.clamp(volts, -ElevatorConfig.MANUAL_MAX_VOLTS, ElevatorConfig.MANUAL_MAX_VOLTS));
  }

  public void stop() {
    io.setVoltage(0);
  }

  @Override
  public void close() {
    stop();
    CommandScheduler.getInstance().unregisterSubsystem(this);
    io.close();
  }
}
