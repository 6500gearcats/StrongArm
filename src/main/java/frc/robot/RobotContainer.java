package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.XboxController.Button;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.subsystems.Arm;
import frc.robot.subsystems.Elevator;

/** Controller bindings for the pivot and extension. */
public class RobotContainer implements AutoCloseable {
  private final Arm arm;
  private final Elevator elevator;
  private final CommandXboxController controller;

  public RobotContainer() {
    this(new Arm(), new Elevator(), new CommandXboxController(Constants.Operator.CONTROLLER_PORT));
  }

  // Constructor injection also lets tests exercise the real bindings using a virtual controller.
  RobotContainer(Arm arm, Elevator elevator, CommandXboxController controller) {
    this.arm = arm;
    this.elevator = elevator;
    this.controller = controller;
    configureBindings();
  }

  private void configureBindings() {
    Trigger teleop =
        new Trigger(() -> DriverStation.isTeleopEnabled() && controller.isConnected());
    Trigger manual =
        teleop.and(controller.leftBumper()).and(controller.rightBumper().negate());
    Trigger characterize =
        teleop.and(controller.rightBumper()).and(controller.leftBumper().negate());

    Trigger elevatorEnabled = teleop.and(controller.rightBumper().negate());
    elevator.setDefaultCommand(elevator.manual(() -> elevatorEnabled.getAsBoolean()
        ? -MathUtil.applyDeadband(controller.getRightY(), Constants.Operator.STICK_DEADBAND)
        : 0.0));

    manual.whileTrue(
        arm.manual(
            () ->
                -MathUtil.applyDeadband(
                    controller.getLeftY(), Constants.Operator.STICK_DEADBAND),
            controller.getHID()::getYButton,
            controller.getHID()::getAButton));

    // Exactly one face button must be held. Conflicting buttons stop the current test.
    characterize
        .and(() -> onlyFaceButton(Button.kY))
        .whileTrue(arm.sysIdQuasistatic(Direction.kForward));
    characterize
        .and(() -> onlyFaceButton(Button.kA))
        .whileTrue(arm.sysIdQuasistatic(Direction.kReverse));
    characterize
        .and(() -> onlyFaceButton(Button.kB))
        .whileTrue(arm.sysIdDynamic(Direction.kForward));
    characterize
        .and(() -> onlyFaceButton(Button.kX))
        .whileTrue(arm.sysIdDynamic(Direction.kReverse));
  }

  private boolean onlyFaceButton(Button selected) {
    for (Button button : new Button[] {Button.kA, Button.kB, Button.kX, Button.kY}) {
      if (controller.getHID().getRawButton(button.value) != (button == selected)) {
        return false;
      }
    }
    return true;
  }

  public void stopMechanisms() {
    arm.stop();
    elevator.stop();
  }

  @Override
  public void close() {
    arm.close();
    elevator.close();
  }
}
