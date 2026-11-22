package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants.ArmSimulation;
import frc.robot.RobotTestBase;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;

class ArmSimulationTest extends RobotTestBase {
  @Test
  void liveDashboardGravityMeasurementReducesSagAndPresetsAlternate() {
    try (Arm arm = new Arm(new ArmIOSim(), ArmSimulation.MIN_ANGLE_RADIANS,
        ArmSimulation.MAX_ANGLE_RADIANS)) {
      ticks(1);
      var pov = new AtomicInteger(-1);
      var command = arm.liveTune(() -> true, pov::get);
      CommandScheduler.getInstance().schedule(command);
      ticks(400);
      double sag = SmartDashboard.getNumber("Arm/AngleDegrees", Double.NaN);
      double holdVoltage = SmartDashboard.getNumber("Arm/AppliedVolts", Double.NaN);
      assertTrue(sag < -0.1);
      assertTrue(holdVoltage > 0);
      SmartDashboard.putNumber("Arm/Tuning/kG", holdVoltage);
      ticks(400);
      assertTrue(Math.abs(SmartDashboard.getNumber("Arm/AngleDegrees", Double.NaN)) < Math.abs(sag) / 4);
      pov.set(90);
      ticks(220);
      assertEquals(-5, SmartDashboard.getNumber("Arm/AngleDegrees", Double.NaN), 0.6);
      ticks(260);
      assertEquals(15, SmartDashboard.getNumber("Arm/AngleDegrees", Double.NaN), 0.6);
      assertTrue(Double.isFinite(SmartDashboard.getNumber("Arm/PositionSetpointVelocityDegPerSec", Double.NaN)));
      command.cancel();
      ticks(1);
      assertEquals(0, SmartDashboard.getNumber("Arm/AppliedVolts", Double.NaN));
    }
  }

  @Test
  void positionMoveReachesTargetAndStopsDriving() {
    var up = new AtomicBoolean(true);
    try (Arm arm = new Arm(new ArmIOSim(),
        ArmSimulation.MIN_ANGLE_RADIANS, ArmSimulation.MAX_ANGLE_RADIANS)) {
      CommandScheduler.getInstance().schedule(arm.manual(() -> 0, up::get, () -> false));
      ticks(3);
      up.set(false);
      double target = SmartDashboard.getNumber("Arm/TargetDegrees", Double.NaN);
      for (int i = 0; i < 250 && SmartDashboard.getBoolean("Arm/PositionMoveActive", true); i++) {
        ticks(1);
      }
      assertFalse(SmartDashboard.getBoolean("Arm/PositionMoveActive", true));
      assertEquals(target, SmartDashboard.getNumber("Arm/AngleDegrees", Double.NaN), 1.2);
      assertEquals(0.0, SmartDashboard.getNumber("Arm/RequestedVolts", Double.NaN));
    }
  }

  @Test
  void modelHasGravityAndProducesFiniteSensorMeasurements() {
    var io = new ArmIOSim();
    var inputs = new ArmIO.Inputs();
    io.updateInputs(inputs);
    double initial = inputs.angleRadians;
    for (int i = 0; i < 10; i++) {
      io.updateInputs(inputs);
    }
    assertTrue(inputs.angleRadians < initial, "An unpowered horizontal arm should fall");
    io.setVoltage(2);
    for (int i = 0; i < 10; i++) {
      io.updateInputs(inputs);
    }
    assertEquals(2.0, inputs.appliedVolts);
    assertTrue(Double.isFinite(inputs.angleRadians));
    assertTrue(Double.isFinite(inputs.velocityRadiansPerSecond));
    assertTrue(Double.isFinite(inputs.currentAmps));
    assertTrue(inputs.configured && inputs.connected);
  }

  @Test
  void simulationExercisesSharedLimitsAndDashboardTelemetry() {
    try (Arm arm =
        new Arm(
            new ArmIOSim(),
            ArmSimulation.MIN_ANGLE_RADIANS,
            ArmSimulation.MAX_ANGLE_RADIANS)) {
      CommandScheduler.getInstance().schedule(arm.manual(() -> 1));
      ticks(100);
      assertTrue(SmartDashboard.getBoolean("Arm/Configured", false));
      assertTrue(SmartDashboard.getBoolean("Arm/FeedbackValid", false));
      double angle = SmartDashboard.getNumber("Arm/AngleDegrees", Double.NaN);
      assertTrue(Double.isFinite(angle));
      assertTrue(angle >= -45 && angle <= 90);
      assertTrue(SmartDashboard.getBoolean("Arm/OutputBlocked", false));
      assertTrue(SmartDashboard.getNumber("Arm/CurrentAmps", -1) >= 0);
      CommandScheduler.getInstance().cancelAll();
    }
  }
}
