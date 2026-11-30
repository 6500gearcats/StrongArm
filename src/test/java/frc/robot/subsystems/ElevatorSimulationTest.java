package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.RobotTestBase;
import org.junit.jupiter.api.Test;

class ElevatorSimulationTest extends RobotTestBase {
  @Test
  void simulatedElevatorTravelsBetweenCalibratedEndpoints() {
    DriverStationSim.setEnabled(false);
    try (var elevator = new Elevator(new ElevatorIOSim())) {
      ticks(2);
      assertEquals(0.0, SmartDashboard.getNumber("Elevator/MotorRotations", Double.NaN));
      assertEquals(0.0, SmartDashboard.getNumber("Elevator/ExtensionCm", Double.NaN));

      DriverStationSim.setEnabled(true);
      ticks(1);
      var extend = elevator.manual(() -> 1);
      CommandScheduler.getInstance().schedule(extend);
      ticks(50);
      double extended = SmartDashboard.getNumber("Elevator/MotorRotations", Double.NaN);
      assertTrue(extended > 1);
      assertEquals(extended * 34.8 / 84.0,
          SmartDashboard.getNumber("Elevator/ExtensionCm", Double.NaN), 1e-9);

      DriverStationSim.setEnabled(false);
      ticks(10);
      DriverStationSim.setEnabled(true);
      ticks(1);
      assertTrue(SmartDashboard.getNumber("Elevator/MotorRotations", Double.NaN) >= extended);
      CommandScheduler.getInstance().schedule(extend);
      ticks(250);
      assertEquals(84.0, SmartDashboard.getNumber("Elevator/MotorRotations", Double.NaN), 1e-9);
      assertEquals(34.8, SmartDashboard.getNumber("Elevator/ExtensionCm", Double.NaN), 1e-9);

      var retract = elevator.manual(() -> -1);
      CommandScheduler.getInstance().schedule(retract);
      ticks(250);
      assertEquals(0.0, SmartDashboard.getNumber("Elevator/MotorRotations", Double.NaN), 1e-9);
      assertEquals(0.0, SmartDashboard.getNumber("Elevator/ExtensionCm", Double.NaN), 1e-9);
      retract.cancel();
    }
  }
}
