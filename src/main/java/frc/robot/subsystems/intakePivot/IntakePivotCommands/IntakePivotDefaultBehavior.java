/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakePivot.IntakePivotCommands;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.intakePivot.IIntakePivot;
import frc.robot.subsystems.intakePivot.IntakePivotConstants;

public class IntakePivotDefaultBehavior extends Command {
  IIntakePivot intakePivot;

  public IntakePivotDefaultBehavior(IIntakePivot intakePivot) {
    this.intakePivot = intakePivot;
    addRequirements(intakePivot);
  }

  @Override
  public void initialize() {
    intakePivot.resetController();
  }

  @Override
  public void execute() {
    intakePivot.setTargetAngle(IntakePivotConstants.kDownSetPoint);
    intakePivot.goToAngle(IntakePivotConstants.kDownSetPoint);
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    intakePivot.setVoltage(
        Volts.of(0)); // Set the motor voltage to the target voltage (which is 0) :)
  }
}
