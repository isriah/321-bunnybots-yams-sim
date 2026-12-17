/* (C) RoboLancers 2026 */
package frc.robot.subsystems.endEffector.commands;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.endEffector.IEndEffector;
import java.util.function.Supplier;

public class EndEffectorGoToVelocities extends Command {
  IEndEffector endEffector;
  Supplier<AngularVelocity> outtakeVelocity;
  Supplier<AngularVelocity> intakeVelocity;

  public EndEffectorGoToVelocities(
      IEndEffector endEffector,
      Supplier<AngularVelocity> outtakeVelocity,
      Supplier<AngularVelocity> intakeVelocity) {
    this.endEffector = endEffector;
    this.outtakeVelocity = outtakeVelocity;
    this.intakeVelocity = intakeVelocity;

    addRequirements(endEffector);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    endEffector.setIntakeTargetVelocity(intakeVelocity.get());
    endEffector.setOuttakeTargetVelocity(outtakeVelocity.get());
    endEffector.goToVelocity(intakeVelocity.get(), outtakeVelocity.get());
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    endEffector.setIntakeTargetVelocity(RPM.of(0));
    endEffector.setOuttakeTargetVelocity(RPM.of(0));
    endEffector.setIntakeVoltage(Volts.of(0));
    endEffector.setOuttakeVoltage(Volts.of(0));
  }
}
