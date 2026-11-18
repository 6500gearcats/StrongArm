package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Arm extends SubsystemBase {

  private final TalonFX armMotor = new TalonFX(12);

  public Arm() {
    // Motor configurations go here
  }

  public void moveArm(double speed) {
    armMotor.set(speed);
  }

  public void stopArm() {
    armMotor.stopMotor();
  }
}