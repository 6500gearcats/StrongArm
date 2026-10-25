package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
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
    assertEquals(2.0, io.output);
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
    assertEquals(2.0, io.output);
    controllerSim.setYButton(true);
    ticks(2);
    assertEquals(0.0, io.output);
    controllerSim.setYButton(false);
    ticks(6);
    assertEquals(2.0, io.output);
    controllerSim.setLeftBumperButton(true);
    ticks(2);
    assertEquals(0.0, io.output);
  }

  @Test
  void controllerDisconnectionStopsManualMotion() {
    controllerSim.setLeftBumperButton(true);
    controllerSim.setLeftY(-1);
    ticks(4);
    assertEquals(2.0, io.output);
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
