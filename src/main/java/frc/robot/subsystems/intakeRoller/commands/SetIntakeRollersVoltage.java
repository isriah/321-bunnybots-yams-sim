/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakeRoller.commands;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.intakeRoller.IIntakeRollers;
import java.util.function.Supplier;

public class SetIntakeRollersVoltage extends Command {

  IIntakeRollers intakeRollers;
  Supplier<Voltage> voltageSupplier;

  public SetIntakeRollersVoltage(IIntakeRollers intakeRollers, Supplier<Voltage> voltageSupplier) {
    this.intakeRollers = intakeRollers;
    this.voltageSupplier = voltageSupplier;
    addRequirements(intakeRollers);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    intakeRollers.setVoltage(voltageSupplier.get());
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    intakeRollers.setVoltage(Volts.of(0));
  }
}
