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

  private void stopCommandsAndArm() {
    CommandScheduler.getInstance().cancelAll();
    container.stopArm();
  }

  @Override
  public void disabledInit() {
    stopCommandsAndArm();
  }

  @Override
  public void autonomousInit() {
    stopCommandsAndArm(); // This training robot has no autonomous motion.
  }

  @Override
  public void teleopInit() {
    stopCommandsAndArm();
  }

  @Override
  public void teleopExit() {
    stopCommandsAndArm();
  }

  @Override
  public void testInit() {
    stopCommandsAndArm();
  }

  @Override
  public void close() {
    stopCommandsAndArm();
    container.close();
    super.close();
  }
}
