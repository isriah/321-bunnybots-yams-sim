/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakePivot.IntakePivotCommands;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.elevator.IElevator;
import frc.robot.subsystems.intakePivot.IIntakePivot;
import java.util.function.Supplier;

public class SetIntakePivotVoltage extends Command {
  IIntakePivot intakePivot;
  IElevator elevator;
  Supplier<Voltage> voltageSupplier;

  public SetIntakePivotVoltage(
      IIntakePivot intakePivot, IElevator elevator, Supplier<Voltage> voltageSupplier) {
    this.intakePivot = intakePivot;
    this.elevator = elevator;
    this.voltageSupplier = voltageSupplier;
    addRequirements(intakePivot);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    if (!elevator.inPivotCollisionZone()) {
      intakePivot.setVoltage(voltageSupplier.get()); // Go to the voltage
    } else {
      intakePivot.setVoltage(Volts.of(0));
    }
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    intakePivot.setVoltage(Volts.of(0));
  }
}
