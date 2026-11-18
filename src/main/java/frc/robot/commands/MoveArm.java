package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Arm;

public class MoveArm extends Command {

  private final Arm m_arm;
  private final double m_speed;

  public MoveArm(Arm arm, double speed) {
    this.m_arm = arm;
    this.m_speed = speed;

    addRequirements(arm);
  }

  @Override
  public void initialize() {
    // Runs once when command starts
  }

  @Override
  public void execute() {
    m_arm.moveArm(m_speed);
  }

  @Override
  public void end(boolean interrupted) {
    m_arm.stopArm();
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}