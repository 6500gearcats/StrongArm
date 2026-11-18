package frc.robot;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.Arm;
import frc.robot.commands.MoveArm;

public class RobotContainer {

  private final Arm arm = new Arm();

  private final CommandXboxController controller = new CommandXboxController(0);

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {

    // Hold A to move arm forward
    controller.a().whileTrue(
        new MoveArm(arm, 0.3));

    // Hold B to move arm backward
    controller.b().whileTrue(
        new MoveArm(arm, -0.3));
  }
}