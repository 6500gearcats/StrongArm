package frc.robot.subsystems;

import frc.robot.Constants.ElevatorConfig;

/** The extension starts fully retracted at zero motor rotations. */
public class ElevatorIOTalonFX extends KrakenIOTalonFX implements ElevatorIO {
  public ElevatorIOTalonFX() {
    super("Elevator", ElevatorConfig.MOTOR_CAN_ID, ElevatorConfig.MOTOR_CLOCKWISE_POSITIVE);
  }
}
