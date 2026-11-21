package frc.robot.subsystems;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import frc.robot.Constants.ElevatorConfig;

/** The extension starts fully retracted at zero motor rotations. */
public class ElevatorIOTalonFX extends KrakenIOTalonFX implements ElevatorIO {
  public ElevatorIOTalonFX() {
    super("Elevator", ElevatorConfig.MOTOR_CAN_ID, ElevatorConfig.MOTOR_CLOCKWISE_POSITIVE,
        ElevatorIOTalonFX::configureTravel);
  }

  private static StatusCode configureTravel(TalonFX motor) {
    // Phoenix soft limits use mechanism rotations. Keep them in motor-shaft turns.
    var feedback = new FeedbackConfigs();
    feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;
    feedback.SensorToMechanismRatio = 1.0;
    var status = motor.getConfigurator().apply(feedback);
    if (!status.isOK()) {
      return status;
    }
    var limits = new SoftwareLimitSwitchConfigs();
    limits.ReverseSoftLimitEnable = true;
    limits.ReverseSoftLimitThreshold = ElevatorConfig.RETRACTED_ROTATIONS;
    limits.ForwardSoftLimitEnable = true;
    limits.ForwardSoftLimitThreshold = ElevatorConfig.EXTENDED_ROTATIONS;
    return motor.getConfigurator().apply(limits);
  }
}
