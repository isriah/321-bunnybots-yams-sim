/* (C) RoboLancers 2026 */
package frc.robot.subsystems.elevator.commands;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.elevator.IElevator;
import java.util.function.Supplier;

public class ElevatorGoToHeight extends Command {

  IElevator elevator;
  Supplier<Distance> heightSupplier;

  public ElevatorGoToHeight(IElevator elevator, Supplier<Distance> heightSupplier) {
    this.elevator = elevator;
    this.heightSupplier = heightSupplier;
    addRequirements(elevator);
  }

  @Override
  public void initialize() {
    elevator.setTargetHeight(heightSupplier.get());
    // elevator.resetController();
  }

  @Override
  public void execute() {
    elevator.setTargetHeight(heightSupplier.get());
    elevator.goToHeight(heightSupplier.get());
  }

  @Override
  public boolean isFinished() {
    return elevator.atHeight(heightSupplier.get());
  }

  @Override
  public void end(boolean interrupted) {
    elevator.runVolts(Volts.of(0));
  }
}
