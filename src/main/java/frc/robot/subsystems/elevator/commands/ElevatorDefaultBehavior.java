/* (C) RoboLancers 2026 */
package frc.robot.subsystems.elevator.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.elevator.ElevatorConstants;
import frc.robot.subsystems.elevator.IElevator;
import frc.robot.subsystems.intakePivot.IIntakePivot;
import frc.robot.subsystems.intakePivot.IntakePivotConstants;

public class ElevatorDefaultBehavior extends Command {

  IElevator elevator;
  IIntakePivot intakePivot;

  public ElevatorDefaultBehavior(IElevator elevator, IIntakePivot intakePivot) {
    this.elevator = elevator;
    this.intakePivot = intakePivot;
    addRequirements(elevator);
  }

  @Override
  public void initialize() {
    //   elevator.resetController();
  }

  @Override
  public void execute() {
    if (!elevator.getHomedState()) {
      return;
    }
    if (Math.abs(intakePivot.getLeftAngle().in(Degrees))
        >= IntakePivotConstants.kElevatorCollisionThreshold.in(Degrees)) {
      elevator.setTargetHeight(ElevatorConstants.kDefaultHeight);
      elevator.goToHeight(ElevatorConstants.kDefaultHeight);
    } else {
      elevator.setTargetHeight(ElevatorConstants.kHoverHeight);
      elevator.goToHeight(ElevatorConstants.kHoverHeight);
    }
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    elevator.runVolts(Volts.of(0));
  }
}
