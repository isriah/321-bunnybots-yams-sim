/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakeRoller.commands;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.intakeRoller.IIntakeRollers;
import java.util.function.Supplier;

public class IntakeRollersGoToVelocity extends Command {
  IIntakeRollers intakeRollers;
  Supplier<AngularVelocity> targetVelocity;

  public IntakeRollersGoToVelocity(
      IIntakeRollers intakeRollers, Supplier<AngularVelocity> targetVelocity) {
    this.intakeRollers = intakeRollers;
    this.targetVelocity = targetVelocity;
    addRequirements(intakeRollers);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    intakeRollers.goToVelocity(targetVelocity.get());
    intakeRollers.setTargetVelocity(targetVelocity.get());
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    intakeRollers.setTargetVelocity(RPM.of(0));
    intakeRollers.setVoltage(Volts.of(0));
  }
}
