/* (C) RoboLancers 2026 */
package frc.robot;

import edu.wpi.first.epilogue.Epilogue;
import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.elevator.commands.HomeElevator;
import frc.robot.subsystems.intakeRoller.CarrotCounter;

@Logged
public class Robot extends TimedRobot {
  private Command m_autonomousCommand;

  private final RobotContainer m_robotContainer;

  private final CarrotCounter carrotCounter = new CarrotCounter();

  public Robot() {
    m_robotContainer = new RobotContainer();
    DataLogManager.start();
    DriverStation.startDataLog(DataLogManager.getLog());
    Epilogue.bind(this);
  }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();

    carrotCounter.update(
        m_robotContainer.getIntakeRollers().gamePieceDetected(),
        m_robotContainer.getEndEffector().gamePieceDetected());
    SmartDashboard.putNumber("CarrotCounter", carrotCounter.getCount());
  }

  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {}

  @Override
  public void disabledExit() {}

  @Override
  public void autonomousInit() {

    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    // CommandScheduler.getInstance()
    //     .schedule(
    //         new HomeElevator(m_robotContainer.getElevator())
    //             .andThen(
    //                 new HomeIntakeWithElevator(
    //                     m_robotContainer.getIntakePivot(), m_robotContainer.getElevator())));
    Command autonomousRoutine =
        (m_autonomousCommand != null)
            ? new HomeElevator(m_robotContainer.getElevator()).andThen(m_autonomousCommand)
            : new HomeElevator(m_robotContainer.getElevator());
    CommandScheduler.getInstance().schedule(autonomousRoutine);
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void autonomousExit() {}

  @Override
  public void teleopInit() {
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
    CommandScheduler.getInstance().schedule(new HomeElevator(m_robotContainer.getElevator()));

    // CommandScheduler.getInstance()
    //     .schedule(
    //         new HomeElevator(m_robotContainer.getElevator())
    //             .andThen(
    //                 new HomeIntakeWithElevator(
    //                     m_robotContainer.getIntakePivot(), m_robotContainer.getElevator())));
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void teleopExit() {}

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {}

  @Override
  public void testExit() {}

  @Override
  public void simulationPeriodic() {
    m_robotContainer.simulationPeriodic();
  }
}
