package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ElevatorConfig;
import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

/** Manual voltage control and rotor telemetry for the arm extension. */
public class Elevator extends SubsystemBase implements AutoCloseable {

  private final TalonFX m_motor = new TalonFX(ElevatorConfig.MOTOR_CAN_ID);
  private Arm m_arm;

  public Elevator(Arm arm) {
    this.m_arm = arm;
    stop();
  }

  public void setSpeed(double speed) {
    if (isPastLimit(0) && speed > 0) {
      m_motor.set(0);
      return;
    }
    m_motor.set(speed);
  }


  @Override
  public void periodic() {
    SmartDashboard.putNumber("Elevator/MotorRotations", m_motor.getPosition().getValueAsDouble());
    SmartDashboard.putNumber("Elevator/ExtensionCm", getTravelFraction() * ElevatorConfig.FULL_EXTENSION_CM);
  }


  public boolean isPastLimit(double step) {
    return getTravelFraction() * ElevatorConfig.FULL_EXTENSION_CM > Math.abs(90 / Math.sin(m_arm.getArmAngle() + step)) - 105;
  }

  public double getTravelFraction(){
    return (m_motor.getPosition().getValueAsDouble() - ElevatorConfig.RETRACTED_ROTATIONS)
        / (ElevatorConfig.EXTENDED_ROTATIONS - ElevatorConfig.RETRACTED_ROTATIONS);
  }

  public void stop() {
    m_motor.stopMotor();
  }

  @Override
  public void close(){

  }
}
