/* (C) RoboLancers 2026 */
package frc.robot.subsystems.elevator.commands;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.elevator.ElevatorConstants;
import frc.robot.subsystems.elevator.IElevator;

public class ElevatorGoToHover extends Command {
  // Sends the elevator to a relatively high position that is not safe for travel but necessary to
  // avoid collision with
  // intake pivot when raising pivot

  IElevator elevator;

  public ElevatorGoToHover(IElevator elevator) {
    this.elevator = elevator;
    addRequirements(elevator);
  }

  @Override
  public void initialize() {
    elevator.setTargetHeight(ElevatorConstants.kHoverHeight);
    // elevator.resetController();
  }

  @Override
  public void execute() {
    elevator.goToHeight(ElevatorConstants.kHoverHeight);
  }

  @Override
  public boolean isFinished() {
    return elevator.atHeight(ElevatorConstants.kHoverHeight);
  }

  @Override
  public void end(boolean interrupted) {
    elevator.runVolts(Volts.of(0));
  }
}
