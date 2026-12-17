/* (C) RoboLancers 2026 */
package frc.robot.subsystems.elevator.commands;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.elevator.IElevator;
import java.util.function.Supplier;

public class SetElevatorVoltage extends Command {

  IElevator elevator;
  Supplier<Voltage> voltageSupplier;

  public SetElevatorVoltage(IElevator elevator, Supplier<Voltage> voltageSupplier) {
    this.elevator = elevator;
    this.voltageSupplier = voltageSupplier;
    addRequirements(elevator);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    elevator.runVolts(voltageSupplier.get());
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
