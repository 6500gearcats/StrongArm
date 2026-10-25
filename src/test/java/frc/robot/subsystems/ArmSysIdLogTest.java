package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.util.datalog.DataLogReader;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.RobotTestBase;
import java.nio.file.Path;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;
import org.junit.jupiter.api.Test;

class ArmSysIdLogTest extends RobotTestBase {
  @Test
  void generatedLogContainsMeasuredValuesRadianUnitsAndAllFourStates() throws Exception {
    FakeArmIO io = new FakeArmIO();
    io.angle = 0.37;
    io.velocity = -0.19;
    io.measuredVolts = 0.63;
    try (Arm arm = new Arm(io, -1, 1)) {
      ticks(1);
      for (Direction direction : Direction.values()) {
        for (boolean quasistatic : new boolean[] {true, false}) {
          Command command =
              quasistatic ? arm.sysIdQuasistatic(direction) : arm.sysIdDynamic(direction);
          CommandScheduler.getInstance().schedule(command);
          ticks(8);
          command.cancel();
          ticks(1);
        }
      }
    }
    DataLogManager.getLog().flush();
    Path file = Path.of(DataLogManager.getLogDir(), "arm-tests.wpilog");
    Map<String, String> units = new HashMap<>();
    Map<String, Double> lastValues = new HashMap<>();
    Set<String> states = new HashSet<>();
    Set<String> expectedStates =
        Set.of(
            "quasistatic-forward",
            "quasistatic-reverse",
            "dynamic-forward",
            "dynamic-reverse",
            "none");
    // The background writer flushes asynchronously on its own wall-clock thread.
    long deadline = System.nanoTime() + 3_000_000_000L;
    while (System.nanoTime() < deadline) {
      Map<Integer, String> names = new HashMap<>();
      DataLogReader reader = new DataLogReader(file.toString());
      assertTrue(reader.isValid());
      for (var record : reader) {
        if (record.isStart()) {
          var start = record.getStartData();
          names.put(start.entry, start.name);
          units.put(start.name, start.metadata);
        } else if (!record.isControl()) {
          String name = names.get(record.getEntry());
          if ("sysid-test-state-arm".equals(name)) {
            states.add(record.getString());
          } else if (name != null && name.endsWith("-arm-motor-arm")) {
            lastValues.put(name, record.getDouble());
          }
        }
      }
      if (lastValues.getOrDefault("voltage-arm-motor-arm", 0.0) == 0.63
          && states.containsAll(expectedStates)) {
        break;
      }
      Thread.sleep(20);
    }
    assertTrue(states.containsAll(expectedStates));
    assertEquals(0.63, lastValues.get("voltage-arm-motor-arm"));
    assertEquals(0.37, lastValues.get("position-arm-motor-arm"));
    assertEquals(-0.19, lastValues.get("velocity-arm-motor-arm"));
    assertEquals(Radians.name(), units.get("position-arm-motor-arm"));
    assertEquals(RadiansPerSecond.name(), units.get("velocity-arm-motor-arm"));
  }
}
