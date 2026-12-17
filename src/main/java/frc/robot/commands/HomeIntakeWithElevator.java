/* (C) RoboLancers 2026 */
package frc.robot.commands;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.elevator.ElevatorConstants;
import frc.robot.subsystems.elevator.IElevator;
import frc.robot.subsystems.intakePivot.IIntakePivot;
import frc.robot.subsystems.intakePivot.IntakePivotConstants;

public class HomeIntakeWithElevator extends Command {
  IIntakePivot intakePivot;
  IElevator elevator;

  public HomeIntakeWithElevator(IIntakePivot intakePivot, IElevator elevator) {
    this.intakePivot = intakePivot;
    this.elevator = elevator;
    addRequirements(intakePivot, elevator);
  }

  @Override
  public void execute() {
    elevator.setTargetHeight(ElevatorConstants.kHoverHeight);
    elevator.goToHeight(ElevatorConstants.kHoverHeight);
    intakePivot.setVoltage(IntakePivotConstants.kIntakeHomingVoltage);
  }

  @Override
  public boolean isFinished() {
    return intakePivot.atHomedPosition();
  }

  @Override
  public void end(boolean interrupted) {
    if (!interrupted) {
      intakePivot.zeroEncoder();
    }
    intakePivot.setVoltage(Volts.of(0));
    elevator.runVolts(Volts.of(0));
  }
}
