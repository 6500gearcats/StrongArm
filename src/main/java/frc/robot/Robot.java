package frc.robot;

import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public class Robot extends TimedRobot {
  private final RobotContainer container;

  public Robot() {
    super(Constants.LOOP_PERIOD_SECONDS);
    DataLogManager.start();
    DriverStation.startDataLog(DataLogManager.getLog());
    container = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  private void stopCommandsAndMechanisms() {
    CommandScheduler.getInstance().cancelAll();
    container.stopMechanisms();
  }

  @Override
  public void disabledInit() {
    stopCommandsAndMechanisms();
  }

  @Override
  public void autonomousInit() {
    stopCommandsAndMechanisms(); // This training robot has no autonomous motion.
  }

  @Override
  public void teleopInit() {
    stopCommandsAndMechanisms();
  }

  @Override
  public void teleopExit() {
    stopCommandsAndMechanisms();
  }

  @Override
  public void testInit() {
    stopCommandsAndMechanisms();
  }

  @Override
  public void close() {
    stopCommandsAndMechanisms();
    container.close();
    super.close();
  }
}
