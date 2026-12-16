package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.XboxController.Button;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.commands.MoveElevator;
import frc.robot.subsystems.Arm;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.Wrist;

/** Controller bindings for the pivot, extension, and wrist. */
public class RobotContainer{
  private final Arm arm;
  private final Elevator elevator;
  private final Wrist wrist;
  private final CommandXboxController joystick;

  public RobotContainer() {
    arm = new Arm();
    elevator = new Elevator(arm);
    wrist = new Wrist();
    joystick = new CommandXboxController(Constants.Operator.CONTROLLER_PORT);


    configureBindings();
  }

  private void configureBindings() {
    joystick.x().whileTrue(new MoveElevator(elevator, 0.1));
    joystick.b().whileTrue(new MoveElevator(elevator, -0.1));




  }
}
