/* (C) RoboLancers 2026 */
package frc.robot.subsystems.elevator.commands;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.elevator.ElevatorConstants;
import frc.robot.subsystems.elevator.IElevator;

public class HomeElevator extends Command {

  IElevator elevator;

  public HomeElevator(IElevator elevator) {
    this.elevator = elevator;
    addRequirements(elevator);
  }

  @Override
  public void execute() {
    elevator.runVolts(ElevatorConstants.kHomingVoltage);
  }

  @Override
  public boolean isFinished() {
    return elevator.atHomedPosition();
  }

  @Override
  public void end(boolean interrupted) {
    if (!interrupted) {
      elevator.zeroElevator();
      elevator.updateZeroedHeight();
      elevator.updateHomedState();
    }
    elevator.runVolts(Volts.of(0));
  }
}
