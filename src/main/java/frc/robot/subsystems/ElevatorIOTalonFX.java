package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Rotations;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Constants.ElevatorConfig;

/** Kraken X44 on the roboRIO bus, using the integrated rotor encoder. */
public class ElevatorIOTalonFX implements ElevatorIO {
  private final TalonFX motor = new TalonFX(ElevatorConfig.MOTOR_CAN_ID, CANBus.roboRIO());
  private final StatusSignal<Angle> rotorPosition = motor.getRotorPosition();
  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(false);
  private final boolean configured;

  public ElevatorIOTalonFX() {
    motor.stopMotor();
    var output = new MotorOutputConfigs();
    output.NeutralMode = NeutralModeValue.Brake;
    output.Inverted = ElevatorConfig.MOTOR_CLOCKWISE_POSITIVE
        ? InvertedValue.Clockwise_Positive
        : InvertedValue.CounterClockwise_Positive;
    var status = motor.getConfigurator().apply(output);
    configured = status.isOK();
    if (!configured) {
      DriverStation.reportError("Elevator motor configuration failed: " + status, false);
    }
    motor.setPosition(0);
    rotorPosition.setUpdateFrequency(50);
  }

  @Override
  public void updateInputs(Inputs inputs) {
    rotorPosition.refresh();
    inputs.motorRotations = rotorPosition.getStatus().isOK()
        ? rotorPosition.getValue().in(Rotations)
        : Double.NaN;
  }

  @Override
  public void setVoltage(double volts) {
    if (!configured || volts == 0 || !motor.setControl(voltageRequest.withOutput(volts)).isOK()) {
      motor.stopMotor();
    }
  }

  @Override
  public void close() {
    motor.stopMotor();
    motor.close();
  }
}
