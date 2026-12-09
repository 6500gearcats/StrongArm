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
public class RobotContainer implements AutoCloseable {
  private boolean startReleasedInTeleop;
  private final Arm arm;
  private final Elevator elevator;
  private final Wrist wrist;
  private final CommandXboxController controller;

  public RobotContainer() {
    this(new Arm(), new Elevator(), new Wrist(),
        new CommandXboxController(Constants.Operator.CONTROLLER_PORT));
  }

  // Constructor injection also lets tests exercise the real bindings using a
  // virtual controller.
  RobotContainer(Arm arm, Elevator elevator, Wrist wrist, CommandXboxController controller) {
    this.arm = arm;
    this.elevator = elevator;
    this.wrist = wrist;
    this.controller = controller;
    configureBindings();
  }

  private void configureBindings() {
    Trigger teleop = new Trigger(() -> DriverStation.isTeleopEnabled() && controller.isConnected());
    Command tune = arm.liveTune(controller::isConnected, controller.getHID()::getPOV);
    CommandScheduler.getInstance().getDefaultButtonLoop().bind(() -> {
      if (!teleop.getAsBoolean()) {
        startReleasedInTeleop = false;
        if (tune.isScheduled()) {
          tune.cancel();
        }
        return;
      }
      if (!controller.getHID().getStartButton()) {
        startReleasedInTeleop = true;
      } else if (startReleasedInTeleop) {
        startReleasedInTeleop = false;
        if (tune.isScheduled()) {
          tune.cancel();
        } else {
          CommandScheduler.getInstance().schedule(tune);
        }
      }
    });
    Trigger normal = teleop.and(() -> !arm.tuningActive());
    Trigger manual = normal.and(controller.leftBumper()).and(controller.rightBumper().negate());
    Trigger characterize = normal.and(controller.rightBumper()).and(controller.leftBumper().negate());

    Trigger manualEnabled = normal.and(controller.rightBumper().negate());
    // elevator.setDefaultCommand(elevator.manual(() -> manualEnabled.getAsBoolean()
    // ? -MathUtil.applyDeadband(controller.getRightY(),
    // Constants.Operator.STICK_DEADBAND)
    // : 0.0, arm));
    controller.x().whileTrue(new MoveElevator(elevator, arm, 0.5));
    controller.b().whileTrue(new MoveElevator(elevator, arm, -0.5));

    Trigger x = controller.x();
    Trigger b = controller.b();
    // manualEnabled.and(x).and(b.negate()).whileTrue(wrist.clockwise());
    // manualEnabled.and(b).and(x.negate()).whileTrue(wrist.counterClockwise());

    manual.whileTrue(
        arm.manual(
            () -> -MathUtil.applyDeadband(
                controller.getLeftY(), Constants.Operator.STICK_DEADBAND),
            controller.getHID()::getYButton,
            controller.getHID()::getAButton, elevator));

    // Exactly one face button must be held. Conflicting buttons stop the current
    // test.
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
    for (Button button : new Button[] { Button.kA, Button.kB, Button.kX, Button.kY }) {
      if (controller.getHID().getRawButton(button.value) != (button == selected)) {
        return false;
      }
    }
    return true;
  }

  public void stopMechanisms() {
    arm.stop();
    elevator.stop();
    wrist.stop();
  }

  @Override
  public void close() {
    arm.close();
    elevator.close();
    wrist.close();
  }
}
