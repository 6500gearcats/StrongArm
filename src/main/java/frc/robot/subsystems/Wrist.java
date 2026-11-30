package frc.robot.subsystems;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.WristConfig;

/** Button-controlled wrist rotation, with positive voltage commanding clockwise motion. */
public class Wrist extends SubsystemBase implements AutoCloseable {
  private final KrakenIO io;
  private final KrakenIO.Inputs inputs = new KrakenIO.Inputs();

  public Wrist() {
    this(RobotBase.isReal()
        ? new KrakenIOTalonFX("Wrist", WristConfig.MOTOR_CAN_ID, WristConfig.MOTOR_CLOCKWISE_POSITIVE)
        : new KrakenIOSim());
  }

  public Wrist(KrakenIO io) {
    this.io = io;
    stop();
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    SmartDashboard.putNumber("Wrist/MotorRotations", inputs.motorRotations);
  }

  public Command clockwise() {
    return runEnd(() -> io.setVoltage(WristConfig.MANUAL_VOLTS), this::stop);
  }

  public Command counterClockwise() {
    return runEnd(() -> io.setVoltage(-WristConfig.MANUAL_VOLTS), this::stop);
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
