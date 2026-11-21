package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.RobotTestBase;
import org.junit.jupiter.api.Test;

class ElevatorSimulationTest extends RobotTestBase {
  @Test
  void simulatedRotorAccumulatesTurnsInBothDirections() {
    try (var elevator = new Elevator(new ElevatorIOSim())) {
      var extend = elevator.manual(() -> 1);
      CommandScheduler.getInstance().schedule(extend);
      ticks(50);
      double extended = SmartDashboard.getNumber("Elevator/MotorRotations", Double.NaN);
      assertTrue(extended > 1);

      var retract = elevator.manual(() -> -1);
      CommandScheduler.getInstance().schedule(retract);
      ticks(120);
      assertTrue(SmartDashboard.getNumber("Elevator/MotorRotations", Double.NaN) < -1);
      retract.cancel();
    }
  }
}
