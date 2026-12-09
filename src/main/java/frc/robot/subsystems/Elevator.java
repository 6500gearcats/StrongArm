package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ElevatorConfig;
import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

/** Manual voltage control and rotor telemetry for the arm extension. */
public class Elevator extends SubsystemBase implements AutoCloseable {
  private final ElevatorIO io;
  private final ElevatorIO.Inputs inputs = new ElevatorIO.Inputs();

  private final TalonFX m_elevator = new TalonFX(ElevatorConfig.MOTOR_CAN_ID);

  public Elevator() {
    this(RobotBase.isReal() ? new ElevatorIOTalonFX() : new ElevatorIOSim());
  }

  public Elevator(ElevatorIO io) {
    this.io = io;
    stop();
  }

  public void setSpeed(Arm arm, double speed) {
    double travelFraction = (inputs.motorRotations - ElevatorConfig.RETRACTED_ROTATIONS)
        / (ElevatorConfig.EXTENDED_ROTATIONS - ElevatorConfig.RETRACTED_ROTATIONS);

    double rotations = inputs.motorRotations;

    if (travelFraction * ElevatorConfig.FULL_EXTENSION_CM > Math.abs(90 / Math.sin(arm.getArmAngle())) - 105
        && speed > 0) {
      m_elevator.set(0);
      return;
    }

    m_elevator.set(speed);
    if(rotations > ElevatorConfig.EXTENDED_ROTATIONS && speed > 0){
      m_elevator.set(0);
    }
    if(rotations < ElevatorConfig.RETRACTED_ROTATIONS && speed < 0){
      m_elevator.set(0);
    }
  }

  private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withSlot(0).withEnableFOC(false);

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    SmartDashboard.putNumber("Elevator/MotorRotations", inputs.motorRotations);
    double travelFraction = (inputs.motorRotations - ElevatorConfig.RETRACTED_ROTATIONS)
        / (ElevatorConfig.EXTENDED_ROTATIONS - ElevatorConfig.RETRACTED_ROTATIONS);
    SmartDashboard.putNumber("Elevator/ExtensionCm", travelFraction * ElevatorConfig.FULL_EXTENSION_CM);
  }

  /** A signed fraction of full manual voltage, positive to extend. */
  // public Command manual(DoubleSupplier demand, Arm arm) {
  // return runEnd(() -> setManualVoltage(demand.getAsDouble() *
  // ElevatorConfig.MANUAL_MAX_VOLTS, arm),
  // this::stop).withName("Elevator Manual");
  // }

  // private void setManualVoltage(double volts, Arm arm) {
  // SmartDashboard.putNumber("Elevator/MaxExtensionDist",
  // Math.abs(90/Math.sin(arm.getArmAngle())) - 95);
  // SmartDashboard.putNumber("Elevator/ElevatorThinkDir", arm.getArmAngle());
  // double travelFraction = (inputs.motorRotations -
  // ElevatorConfig.RETRACTED_ROTATIONS)
  // / (ElevatorConfig.EXTENDED_ROTATIONS - ElevatorConfig.RETRACTED_ROTATIONS);

  // double rotations = inputs.motorRotations;
  // if (!Double.isFinite(volts) || !Double.isFinite(rotations)
  // || (volts < 0 && rotations <= ElevatorConfig.RETRACTED_ROTATIONS)
  // || (volts > 0 && rotations >= ElevatorConfig.EXTENDED_ROTATIONS)) {
  // stop();
  // return;
  // }
  // if (travelFraction * ElevatorConfig.FULL_EXTENSION_CM >
  // Math.abs(90/Math.sin(arm.getArmAngle())) - 105 && volts > 0) {
  // io.setVoltage(0);
  // return;
  // }
  // io.setVoltage(MathUtil.clamp(volts, -ElevatorConfig.MANUAL_MAX_VOLTS,
  // ElevatorConfig.MANUAL_MAX_VOLTS));

  // }

  public boolean isPastLimit(Arm arm, double step) {
    double travelFraction = (inputs.motorRotations - ElevatorConfig.RETRACTED_ROTATIONS)
        / (ElevatorConfig.EXTENDED_ROTATIONS - ElevatorConfig.RETRACTED_ROTATIONS);
    return travelFraction * ElevatorConfig.FULL_EXTENSION_CM > Math.abs(90 / Math.sin(arm.getArmAngle() + step)) - 105;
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
