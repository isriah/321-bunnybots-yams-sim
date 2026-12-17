/* (C) RoboLancers 2026 */
package frc.robot.subsystems.endEffector.commands;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.endEffector.IEndEffector;
import java.util.function.Supplier;

public class SetEndEffectorVoltages extends Command {

  IEndEffector endEffector;
  Supplier<Voltage> intakeVoltageSupplier;
  Supplier<Voltage> outtakeVoltageSupplier;

  public SetEndEffectorVoltages(
      IEndEffector endEffector,
      Supplier<Voltage> intakeVoltageSupplier,
      Supplier<Voltage> outtakeVoltageSupplier) {
    this.endEffector = endEffector;
    this.intakeVoltageSupplier = intakeVoltageSupplier;
    this.outtakeVoltageSupplier = outtakeVoltageSupplier;
    addRequirements(endEffector);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    endEffector.setIntakeVoltage(intakeVoltageSupplier.get());
    endEffector.setOuttakeVoltage(outtakeVoltageSupplier.get());
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    endEffector.setIntakeVoltage(Volts.of(0));
    endEffector.setOuttakeVoltage(Volts.of(0));
  }
}
