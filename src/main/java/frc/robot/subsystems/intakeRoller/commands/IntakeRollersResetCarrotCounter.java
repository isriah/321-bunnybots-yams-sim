/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakeRoller.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.intakeRoller.IIntakeRollers;

public class IntakeRollersResetCarrotCounter extends Command {

  IIntakeRollers intakeRollers;

  public IntakeRollersResetCarrotCounter(IIntakeRollers intakeRollers) {
    this.intakeRollers = intakeRollers;
    addRequirements(intakeRollers);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {}

  @Override
  public boolean isFinished() {
    return true;
  }

  @Override
  public void end(boolean interrupted) {
    intakeRollers.counterReset();
  }
}
