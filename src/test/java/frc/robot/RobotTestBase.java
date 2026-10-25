package frc.robot;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;

/** Run real scheduler and command lifecycles against a deterministic HAL clock. */
public abstract class RobotTestBase {
  private static boolean loggingStarted;

  @BeforeAll
  static void initializeHalAndLogging() throws IOException {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    if (!loggingStarted) {
      Path logRoot = Path.of("build", "test-logs").toAbsolutePath();
      Files.createDirectories(logRoot);
      Path logDirectory = Files.createTempDirectory(logRoot, "run-");
      DataLogManager.start(logDirectory.toString(), "arm-tests.wpilog", 0.01);
      loggingStarted = true;
    }
    DriverStation.silenceJoystickConnectionWarning(true);
  }

  @BeforeEach
  void enableTeleop() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().getDefaultButtonLoop().clear();
    CommandScheduler.getInstance().enable();
    DriverStationSim.resetData();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setTest(false);
    DriverStationSim.notifyNewData();
    RoboRioSim.setVInVoltage(12.0);
  }

  @AfterEach
  void resetSchedulerAndDriverStation() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().getDefaultButtonLoop().clear();
    CommandScheduler.getInstance().clearComposedCommands();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  protected void ticks(int count) {
    for (int i = 0; i < count; i++) {
      SimHooks.stepTiming(Constants.LOOP_PERIOD_SECONDS);
      DriverStationSim.notifyNewData();
      CommandScheduler.getInstance().run();
    }
  }
}
