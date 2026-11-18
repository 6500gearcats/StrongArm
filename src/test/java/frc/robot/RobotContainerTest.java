package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.ArmControl;
import frc.robot.subsystems.Arm;
import frc.robot.subsystems.FakeArmIO;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

class RobotContainerTest extends RobotTestBase {
  private FakeArmIO io;
  private RobotContainer container;
  private XboxControllerSim controllerSim;

  @BeforeEach
  void createContainer() {
    io = new FakeArmIO();
    var controller = new CommandXboxController(0);
    controllerSim = new XboxControllerSim(controller.getHID());
    controllerSim.setButtonCount(10);
    controllerSim.setAxisCount(6);
    controllerSim.setPOVCount(1);
    controllerSim.notifyNewData();
    container = new RobotContainer(new Arm(io, -1, 1), controller);
    ticks(2);
  }

  @AfterEach
  void closeContainer() {
    CommandScheduler.getInstance().cancelAll();
    container.close();
  }

  @Test
  void manualRequiresDeadmanAndReleaseStops() {
    controllerSim.setLeftY(-1);
    ticks(4);
    assertEquals(0.0, io.output);
    controllerSim.setLeftBumperButton(true);
    ticks(4);
    assertEquals(ArmControl.MANUAL_MAX_VOLTS, io.output);
    controllerSim.setLeftBumperButton(false);
    ticks(2);
    assertEquals(0.0, io.output);
  }

  @Test
  void stickDeadbandPreventsUnintendedMotion() {
    controllerSim.setLeftBumperButton(true);
    controllerSim.setLeftY(-0.05);
    ticks(4);
    assertEquals(0.0, io.output, 1e-9);
  }

  @Test
  void manualButtonsNudgeOncePerPressAndCancelOnDeadmanRelease() {
    io.angle = Math.toRadians(20);
    controllerSim.setLeftBumperButton(true);
    controllerSim.setYButton(true);
    ticks(10);
    assertEquals(25, SmartDashboard.getNumber("Arm/TargetDegrees", Double.NaN), 1e-9);
    assertEquals(Math.toRadians(25), io.positionTarget, 1e-9);

    controllerSim.setYButton(false);
    io.angle = Math.toRadians(23);
    ticks(3);
    assertEquals(25, SmartDashboard.getNumber("Arm/TargetDegrees", Double.NaN), 1e-9);
    assertEquals(Math.toRadians(25), io.positionTarget, 1e-9);

    controllerSim.setAButton(true);
    ticks(50);
    assertEquals(20, SmartDashboard.getNumber("Arm/TargetDegrees", Double.NaN), 1e-9);
    assertEquals(20, SmartDashboard.getNumber("Arm/PositionSetpointDegrees", Double.NaN), 1e-9);
    assertEquals(Math.toRadians(20), io.positionTarget, 1e-9);

    controllerSim.setAButton(false);
    controllerSim.setLeftBumperButton(false);
    ticks(2);
    assertEquals(0.0, io.output);
    assertTrue(Double.isNaN(io.positionTarget));
    assertTrue(Double.isNaN(SmartDashboard.getNumber("Arm/TargetDegrees", 0)));
  }

  @Test
  void positionMoveDropsTargetOnFeedbackLoss() {
    controllerSim.setLeftBumperButton(true);
    controllerSim.setYButton(true);
    ticks(3);
    assertEquals(Math.toRadians(5), io.positionTarget, 1e-9);

    io.age = ArmControl.MAX_FEEDBACK_AGE_SECONDS + 0.01;
    ticks(2);
    assertEquals(0.0, io.output);
    assertTrue(Double.isNaN(io.positionTarget));
    io.age = 0;
    ticks(3);
    assertEquals(0.0, io.output);
    assertTrue(Double.isNaN(io.positionTarget));
    assertTrue(Double.isNaN(SmartDashboard.getNumber("Arm/TargetDegrees", 0)));
  }

  @ParameterizedTest
  @CsvSource({"4, 1", "1, -1", "2, 1", "3, -1"})
  void faceButtonsRunTheFourTestsAndReleaseStops(int button, double sign) {
    controllerSim.setRightBumperButton(true);
    controllerSim.setRawButton(button, true);
    ticks(12);
    assertTrue(io.output * sign > 0);
    controllerSim.setRawButton(button, false);
    ticks(2);
    assertEquals(0.0, io.output);
  }

  @Test
  void conflictingBumpersOrFaceButtonsStopMotion() {
    controllerSim.setRightBumperButton(true);
    controllerSim.setBButton(true);
    ticks(6);
    assertEquals(ArmControl.SYSID_STEP_VOLTS, io.output);
    controllerSim.setYButton(true);
    ticks(2);
    assertEquals(0.0, io.output);
    controllerSim.setYButton(false);
    ticks(6);
    assertEquals(ArmControl.SYSID_STEP_VOLTS, io.output);
    controllerSim.setLeftBumperButton(true);
    ticks(2);
    assertEquals(0.0, io.output);
  }

  @Test
  void controllerDisconnectionStopsManualMotion() {
    controllerSim.setLeftBumperButton(true);
    controllerSim.setLeftY(-1);
    ticks(4);
    assertEquals(ArmControl.MANUAL_MAX_VOLTS, io.output);
    controllerSim.setAxisCount(0);
    controllerSim.setButtonCount(0);
    controllerSim.setPOVCount(0);
    ticks(2);
    assertEquals(0.0, io.output);
  }

  @Test
  void heldControlsCannotOperateInAutonomous() {
    controllerSim.setRightBumperButton(true);
    controllerSim.setBButton(true);
    DriverStationSim.setAutonomous(true);
    ticks(6);
    assertEquals(0.0, io.output);
  }
}
