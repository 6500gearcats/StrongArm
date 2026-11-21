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
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.ElevatorIO;
import frc.robot.subsystems.FakeArmIO;
import frc.robot.subsystems.Wrist;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

class RobotContainerTest extends RobotTestBase {
  private FakeArmIO io;
  private final RecordingMotorIO elevatorIO = new RecordingMotorIO();
  private final RecordingMotorIO wristIO = new RecordingMotorIO();
  private Elevator elevator;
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
    elevator = new Elevator(elevatorIO);
    elevatorIO.rotations = 42.0; // Start away from both stops for manual binding tests.
    container = new RobotContainer(new Arm(io, -1, 1), elevator, new Wrist(wristIO), controller);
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
    assertEquals(0.0, wristIO.volts);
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
    controllerSim.setRightY(1);
    controllerSim.setXButton(true);
    ticks(4);
    assertEquals(ArmControl.MANUAL_MAX_VOLTS, io.output);
    assertEquals(-4.0, elevatorIO.volts);
    assertEquals(4.0, wristIO.volts);
    controllerSim.setAxisCount(0);
    controllerSim.setButtonCount(0);
    controllerSim.setPOVCount(0);
    ticks(2);
    assertEquals(0.0, io.output);
    assertEquals(0.0, elevatorIO.volts);
    assertEquals(0.0, wristIO.volts);
  }

  @Test
  void wristJogsWhileOneButtonIsHeldAndStopsForConflictsOrRelease() {
    controllerSim.setXButton(true);
    ticks(2);
    assertEquals(4.0, wristIO.volts);
    controllerSim.setBButton(true);
    ticks(1);
    assertEquals(0.0, wristIO.volts);
    controllerSim.setXButton(false);
    ticks(2);
    assertEquals(-4.0, wristIO.volts);
    controllerSim.setBButton(false);
    ticks(1);
    assertEquals(0.0, wristIO.volts);
  }

  @Test
  void rightBumperTransfersHeldXFromWristToPivotSysId() {
    controllerSim.setXButton(true);
    ticks(2);
    assertEquals(4.0, wristIO.volts);
    controllerSim.setRightBumperButton(true);
    ticks(4);
    assertEquals(0.0, wristIO.volts);
    assertEquals(-ArmControl.SYSID_STEP_VOLTS, io.output);
  }

  @ParameterizedTest
  @CsvSource({"-1, 4", "-0.55, 2", "-0.09, 0", "0, 0", "0.09, 0", "0.55, -2", "1, -4"})
  void rightStickAloneCommandsProportionalElevatorVoltage(double rightY, double volts) {
    controllerSim.setRightY(rightY);
    ticks(2);
    assertEquals(volts, elevatorIO.volts, 1e-6);
    controllerSim.setRightY(0);
    ticks(1);
    assertEquals(0.0, elevatorIO.volts, 1e-6);
  }

  @ParameterizedTest
  @CsvSource({"2, 4", "-2, -4"})
  void elevatorCapsOutOfRangeDemandAndStopsOnCancellation(double demand, double volts) {
    var command = elevator.manual(() -> demand);
    CommandScheduler.getInstance().schedule(command);
    ticks(1);
    assertEquals(volts, elevatorIO.volts);
    command.cancel();
    assertEquals(0.0, elevatorIO.volts);
  }

  @Test
  void rightBumperStopsElevatorThroughoutPivotCharacterization() {
    controllerSim.setRightY(-1);
    ticks(2);
    assertEquals(4.0, elevatorIO.volts);
    controllerSim.setRightBumperButton(true);
    ticks(1);
    assertEquals(0.0, elevatorIO.volts);
    controllerSim.setBButton(true);
    ticks(6);
    assertTrue(io.output > 0);
    assertEquals(0.0, elevatorIO.volts);
    controllerSim.setRightBumperButton(false);
    ticks(2);
    assertEquals(4.0, elevatorIO.volts);
  }

  @ParameterizedTest
  @CsvSource({"0, 1", "-0.25, 1", "84, -1", "84.25, -1"})
  void elevatorStopsHeldJogAtLimitAndAllowsReturn(double limitReading, double outwardStick) {
    controllerSim.setRightY(outwardStick);
    ticks(1);
    assertEquals(-4 * outwardStick, elevatorIO.volts);
    elevatorIO.rotations = limitReading;
    ticks(1);
    assertEquals(0.0, elevatorIO.volts);
    controllerSim.setRightY(-outwardStick);
    ticks(1);
    assertEquals(4 * outwardStick, elevatorIO.volts);
  }

  @Test
  void elevatorStopsIfPositionBecomesUnavailable() {
    controllerSim.setRightY(-1);
    ticks(1);
    assertEquals(4.0, elevatorIO.volts);
    elevatorIO.rotations = Double.NaN;
    ticks(1);
    assertEquals(0.0, elevatorIO.volts);
    assertTrue(Double.isNaN(SmartDashboard.getNumber("Elevator/ExtensionCm", 0)));
  }

  @Test
  void leavingTeleopStopsElevatorAndDisabledTelemetryStillUpdates() {
    controllerSim.setRightY(-1);
    ticks(2);
    assertEquals(4.0, elevatorIO.volts);
    DriverStationSim.setAutonomous(true);
    ticks(2);
    assertEquals(0.0, elevatorIO.volts);
    DriverStationSim.setAutonomous(false);
    ticks(2);
    assertEquals(4.0, elevatorIO.volts);
    DriverStationSim.setEnabled(false);
    elevatorIO.rotations = -17.375;
    ticks(2);
    assertEquals(0.0, elevatorIO.volts);
    assertEquals(-17.375, SmartDashboard.getNumber("Elevator/MotorRotations", Double.NaN));
    elevatorIO.rotations = 31.625;
    ticks(1);
    assertEquals(31.625, SmartDashboard.getNumber("Elevator/MotorRotations", Double.NaN));
  }

  @Test
  void wristStopsOutsideTeleopAndReportsMotorTurnsWhileDisabled() {
    controllerSim.setBButton(true);
    ticks(2);
    assertEquals(-4.0, wristIO.volts);
    DriverStationSim.setAutonomous(true);
    ticks(1);
    assertEquals(0.0, wristIO.volts);
    DriverStationSim.setAutonomous(false);
    ticks(2);
    assertEquals(-4.0, wristIO.volts);
    DriverStationSim.setEnabled(false);
    wristIO.rotations = -8.75;
    ticks(2);
    assertEquals(0.0, wristIO.volts);
    assertEquals(-8.75, SmartDashboard.getNumber("Wrist/MotorRotations", Double.NaN));
  }

  private static class RecordingMotorIO implements ElevatorIO {
    double volts;
    double rotations;

    @Override
    public void setVoltage(double volts) {
      this.volts = volts;
    }

    @Override
    public void updateInputs(Inputs inputs) {
      inputs.motorRotations = rotations;
    }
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
