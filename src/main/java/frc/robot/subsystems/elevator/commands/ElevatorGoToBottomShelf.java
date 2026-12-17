/* (C) RoboLancers 2026 */
package frc.robot.subsystems.elevator.commands;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.elevator.ElevatorConstants;
import frc.robot.subsystems.elevator.IElevator;

public class ElevatorGoToBottomShelf extends Command {

  IElevator elevator;

  public ElevatorGoToBottomShelf(IElevator elevator) {
    this.elevator = elevator;
    addRequirements(elevator);
  }

  @Override
  public void initialize() {
    elevator.setTargetHeight(ElevatorConstants.kShelveLevelOne);
    //   elevator.resetController();
  }

  @Override
  public void execute() {
    elevator.goToHeight(ElevatorConstants.kShelveLevelOne);
  }

  @Override
  public boolean isFinished() {
    return elevator.atHeight(ElevatorConstants.kShelveLevelOne);
  }

  @Override
  public void end(boolean interrupted) {
    elevator.runVolts(Volts.of(0));
  }
}
