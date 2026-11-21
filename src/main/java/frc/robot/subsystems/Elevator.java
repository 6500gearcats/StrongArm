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
  }

  /** A signed fraction of full manual voltage, positive to extend. */
  public Command manual(DoubleSupplier demand) {
    return runEnd(() -> {
      double volts = demand.getAsDouble() * ElevatorConfig.MANUAL_MAX_VOLTS;
      io.setVoltage(Double.isFinite(volts)
          ? MathUtil.clamp(volts, -ElevatorConfig.MANUAL_MAX_VOLTS, ElevatorConfig.MANUAL_MAX_VOLTS)
          : 0.0);
    }, this::stop).withName("Elevator Manual");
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
