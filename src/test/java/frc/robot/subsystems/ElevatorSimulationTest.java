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
  void simulatedRotorAccumulatesTurnsInBothDirections() {
    DriverStationSim.setEnabled(false);
    try (var elevator = new Elevator(new ElevatorIOSim())) {
      ticks(2);
      assertEquals(0.0, SmartDashboard.getNumber("Elevator/MotorRotations", Double.NaN));

      DriverStationSim.setEnabled(true);
      ticks(1);
      var extend = elevator.manual(() -> 1);
      CommandScheduler.getInstance().schedule(extend);
      ticks(50);
      double extended = SmartDashboard.getNumber("Elevator/MotorRotations", Double.NaN);
      assertTrue(extended > 1);

      DriverStationSim.setEnabled(false);
      ticks(10);
      DriverStationSim.setEnabled(true);
      ticks(1);
      assertTrue(SmartDashboard.getNumber("Elevator/MotorRotations", Double.NaN) >= extended);

      var retract = elevator.manual(() -> -1);
      CommandScheduler.getInstance().schedule(retract);
      ticks(120);
      assertTrue(SmartDashboard.getNumber("Elevator/MotorRotations", Double.NaN) < -1);
      retract.cancel();
    }
  }
}
