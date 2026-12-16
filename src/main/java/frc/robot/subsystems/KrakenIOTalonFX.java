package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Rotations;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.DriverStation;
import java.util.function.Function;

/** Kraken X44 on the roboRIO bus, using the integrated rotor encoder. */
class KrakenIOTalonFX implements KrakenIO {
  private final TalonFX motor;
  private final StatusSignal<Angle> rotorPosition;
  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(false);
  private final boolean configured;

  KrakenIOTalonFX(String mechanism, int canId, boolean clockwisePositive) {
    this(mechanism, canId, clockwisePositive, motor -> StatusCode.OK);
  }

  KrakenIOTalonFX(String mechanism, int canId, boolean clockwisePositive,
      Function<TalonFX, StatusCode> configureMechanism) {
    motor = new TalonFX(canId, CANBus.roboRIO());
    rotorPosition = motor.getRotorPosition();
    motor.stopMotor();
    var output = new MotorOutputConfigs();
    output.NeutralMode = NeutralModeValue.Coast;
    output.Inverted = clockwisePositive
        ? InvertedValue.Clockwise_Positive
        : InvertedValue.CounterClockwise_Positive;
    var status = motor.getConfigurator().apply(output);
    if (status.isOK()) {
      status = configureMechanism.apply(motor);
    }
    if (status.isOK()) {
      // Report motor rotations relative to robot program startup.
      status = motor.setPosition(0.0);
      if (!status.isOK()) {
        DriverStation.reportError(mechanism + " startup zero failed: " + status, false);
      }
    } else {
      DriverStation.reportError(mechanism + " motor configuration failed: " + status, false);
    }
    configured = status.isOK();
    rotorPosition.setUpdateFrequency(50);
  }

  @Override
  public void updateInputs(Inputs inputs) {
    rotorPosition.refresh();
    inputs.motorRotations = configured && rotorPosition.getStatus().isOK()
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
