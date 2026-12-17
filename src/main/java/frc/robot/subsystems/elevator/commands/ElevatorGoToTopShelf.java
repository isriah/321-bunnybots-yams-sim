/* (C) RoboLancers 2026 */
package frc.robot.subsystems.elevator.commands;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.elevator.ElevatorConstants;
import frc.robot.subsystems.elevator.IElevator;

public class ElevatorGoToTopShelf extends Command {

  IElevator elevator;

  public ElevatorGoToTopShelf(IElevator elevator) {
    this.elevator = elevator;
    addRequirements(elevator);
  }

  @Override
  public void initialize() {
    elevator.setTargetHeight(ElevatorConstants.kShelveLevelThree);
    // elevator.resetController();
  }

  @Override
  public void execute() {
    elevator.goToHeight(ElevatorConstants.kShelveLevelThree);
  }

  @Override
  public boolean isFinished() {
    return elevator.atHeight(ElevatorConstants.kShelveLevelThree);
  }

  @Override
  public void end(boolean interrupted) {
    elevator.runVolts(Volts.of(0));
  }
}
