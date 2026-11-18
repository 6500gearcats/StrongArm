package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.Constants;
import frc.robot.Constants.ArmControl;
import frc.robot.Constants.ArmHardware;
import frc.robot.RobotTestBase;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

class ArmTest extends RobotTestBase {
  private FakeArmIO io;
  private Arm arm;

  @BeforeEach
  void createArm() {
    io = new FakeArmIO();
    arm = new Arm(io, -1.0, 1.0);
    ticks(1);
  }

  @AfterEach
  void closeArm() {
    CommandScheduler.getInstance().cancelAll();
    arm.close();
  }

  @Test
  void manualDemandIsCappedAndCancellationStopsOutput() {
    Command command = arm.manual(() -> 10);
    CommandScheduler.getInstance().schedule(command);
    ticks(4);
    assertEquals(ArmControl.MANUAL_MAX_VOLTS, io.output);
    command.cancel();
    assertEquals(0.0, io.output);
  }

  @Test
  void positionNudgeClampsToRealUpperLimit() {
    CommandScheduler.getInstance().cancelAll();
    arm.close();
    io.angle = Math.toRadians(98);
    arm = new Arm(io, ArmHardware.MIN_ANGLE_RADIANS, ArmHardware.MAX_ANGLE_RADIANS);
    ticks(1);
    assertEquals(98, SmartDashboard.getNumber("Arm/AngleDegrees", Double.NaN), 1e-9);
    assertTrue(SmartDashboard.getBoolean("Arm/PositionHoldAvailable", false));
    Command hold = arm.manual(() -> 0, () -> true, () -> false);
    CommandScheduler.getInstance().schedule(hold);
    ticks(4);
    assertTrue(hold.isScheduled());
    assertEquals(Math.toRadians(100), io.positionTarget, 1e-9);
    assertEquals(100, SmartDashboard.getNumber("Arm/TargetDegrees", Double.NaN), 1e-9);
    io.angle = Math.toRadians(100);
    ticks(1);
    assertEquals(0.0, io.output);
    assertTrue(Double.isNaN(io.positionTarget));
  }

  @Test
  void positionMoveStopsOnceSettledAndWaitsForAnotherTap() {
    var up = new AtomicBoolean(true);
    io.angle = Math.toRadians(15);
    ticks(1);
    CommandScheduler.getInstance().schedule(arm.manual(() -> 0, up::get, () -> false));
    ticks(35);
    io.angle = Math.toRadians(20);
    io.velocity = Math.toRadians(10);
    ticks(2);
    assertEquals(Math.toRadians(20), io.positionTarget, 1e-9);

    io.velocity = 0;
    ticks(2);
    assertEquals(0.0, io.output);
    assertTrue(Double.isNaN(io.positionTarget));
    assertFalse(SmartDashboard.getBoolean("Arm/PositionMoveActive", true));

    io.angle = Math.toRadians(18);
    ticks(5);
    assertEquals(0.0, io.output);
    assertTrue(Double.isNaN(io.positionTarget));

    up.set(false);
    ticks(1);
    up.set(true);
    ticks(2);
    assertEquals(25, SmartDashboard.getNumber("Arm/TargetDegrees", Double.NaN), 1e-9);
    assertEquals(Math.toRadians(25), io.positionTarget, 1e-9);
  }

  @Test
  void rejectedPositionRequestStopsAndClearsTheTarget() {
    io.acceptsPosition = false;
    CommandScheduler.getInstance().schedule(arm.manual(() -> 0, () -> true, () -> false));
    ticks(3);
    assertTrue(SmartDashboard.getBoolean("Arm/OutputBlocked", false));
    assertTrue(Double.isNaN(SmartDashboard.getNumber("Arm/TargetDegrees", 0)));
    assertEquals(0.0, io.output);
  }

  @Test
  void unconfiguredHardwareCannotMove() {
    io.configured = false;
    CommandScheduler.getInstance().schedule(arm.manual(() -> 1));
    ticks(4);
    assertEquals(0, io.output);
    assertFalse(SmartDashboard.getBoolean("Arm/Configured", true));
  }

  @Test
  void unsetRealHardwareNeverConstructsInvalidCanDevices() {
    try (var hardware = new ArmIOTalonFX(false)) {
      var inputs = new ArmIO.Inputs();
      hardware.updateInputs(inputs);
      hardware.setVoltage(2);
      assertFalse(inputs.configured);
      assertFalse(inputs.connected);
      assertTrue(inputs.configurationStatus.contains("locked"));
    }
  }

  @ParameterizedTest
  @CsvSource({"1.1, 1, 0", "1.1, -1, -1", "-1.1, -1, 0", "-1.1, 1, 1"})
  void limitsBlockOnlyMotionFartherOutsideTravel(double angle, double demand, double outputFraction) {
    io.angle = angle;
    CommandScheduler.getInstance().schedule(arm.manual(() -> demand));
    ticks(4);
    assertEquals(outputFraction * ArmControl.MANUAL_MAX_VOLTS, io.output);
  }

  @ParameterizedTest
  @ValueSource(
      strings = {"disconnected", "stale", "invalid-angle", "invalid-velocity", "invalid-voltage"})
  void feedbackFaultStopsAnAlreadyMovingArm(String fault) {
    CommandScheduler.getInstance().schedule(arm.manual(() -> 1));
    ticks(4);
    assertEquals(ArmControl.MANUAL_MAX_VOLTS, io.output);
    switch (fault) {
      case "disconnected" -> io.connected = false;
      case "stale" -> io.age = 0.11;
      case "invalid-angle" -> io.angle = Double.NaN;
      case "invalid-velocity" -> io.velocity = Double.NaN;
      case "invalid-voltage" -> io.measuredVolts = Double.NaN;
      default -> throw new IllegalArgumentException(fault);
    }
    ticks(1);
    assertEquals(0.0, io.output);
    assertFalse(SmartDashboard.getBoolean("Arm/FeedbackValid", true));
  }

  @ParameterizedTest
  @ValueSource(strings = {"disabled", "autonomous", "test"})
  void leavingTeleopStopsManualOutput(String mode) {
    CommandScheduler.getInstance().schedule(arm.manual(() -> 1));
    ticks(4);
    assertEquals(ArmControl.MANUAL_MAX_VOLTS, io.output);
    switch (mode) {
      case "disabled" -> DriverStationSim.setEnabled(false);
      case "autonomous" -> DriverStationSim.setAutonomous(true);
      case "test" -> DriverStationSim.setTest(true);
      default -> throw new IllegalArgumentException(mode);
    }
    ticks(1);
    assertEquals(0.0, io.output);
  }

  @ParameterizedTest
  @CsvSource({"true, true", "true, false", "false, true", "false, false"})
  void eachSysIdTestAppliesItsWaveformAndStopsOnCancellation(boolean quasistatic, boolean forward) {
    Command command = routine(quasistatic, forward);
    CommandScheduler.getInstance().schedule(command);
    ticks(12);
    assertTrue(command.isScheduled());
    double first = Math.abs(io.output);
    assertEquals(forward ? 1.0 : -1.0, Math.signum(io.output));
    ticks(10);
    if (quasistatic) {
      assertEquals(ArmControl.SYSID_RAMP_VOLTS_PER_SECOND * 0.20, Math.abs(io.output) - first, 1e-5);
    } else {
      assertEquals(ArmControl.SYSID_STEP_VOLTS, Math.abs(io.output));
    }
    command.cancel();
    assertEquals(0.0, io.output);
  }

  @ParameterizedTest
  @CsvSource({"true, true", "true, false", "false, true", "false, false"})
  void eachSysIdTestTimesOut(boolean quasistatic, boolean forward) {
    Command command = routine(quasistatic, forward);
    CommandScheduler.getInstance().schedule(command);
    ticks((int) Math.ceil(ArmControl.SYSID_TIMEOUT_SECONDS / Constants.LOOP_PERIOD_SECONDS) + 2);
    assertFalse(command.isScheduled());
    assertEquals(0.0, io.output);
  }

  @ParameterizedTest
  @ValueSource(strings = {"limit", "stale", "disconnected", "unconfigured", "autonomous"})
  void sysIdEndsWhenMotionIsBlocked(String cause) {
    Command command = arm.sysIdDynamic(Direction.kForward);
    CommandScheduler.getInstance().schedule(command);
    ticks(6);
    assertEquals(ArmControl.SYSID_STEP_VOLTS, io.output);
    switch (cause) {
      case "limit" -> io.angle = 1.0;
      case "stale" -> io.age = 0.11;
      case "disconnected" -> io.connected = false;
      case "unconfigured" -> io.configured = false;
      case "autonomous" -> DriverStationSim.setAutonomous(true);
      default -> throw new IllegalArgumentException(cause);
    }
    ticks(2);
    assertFalse(command.isScheduled());
    assertEquals(0.0, io.output);
  }

  @Test
  void sysIdCannotStartIntoAnExistingLimit() {
    io.angle = 1.0;
    ticks(1);
    Command command = arm.sysIdQuasistatic(Direction.kForward);
    CommandScheduler.getInstance().schedule(command);
    ticks(4);
    assertFalse(command.isScheduled());
    assertEquals(0.0, io.output);
  }

  private Command routine(boolean quasistatic, boolean forward) {
    Direction direction = forward ? Direction.kForward : Direction.kReverse;
    return quasistatic ? arm.sysIdQuasistatic(direction) : arm.sysIdDynamic(direction);
  }
}
