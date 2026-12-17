/* (C) RoboLancers 2026 */
package frc.robot.subsystems.endEffector.commands;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.endEffector.EndEffectorConstants;
import frc.robot.subsystems.endEffector.IEndEffector;

public class EndEffectorGoToReverseVelocities extends Command {
  IEndEffector endEffector;

  public EndEffectorGoToReverseVelocities(IEndEffector endEffector) {
    this.endEffector = endEffector;

    addRequirements(endEffector);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    endEffector.setIntakeTargetVelocity(EndEffectorConstants.kReverseVelocity);
    endEffector.setOuttakeTargetVelocity(EndEffectorConstants.kReverseVelocity);
    endEffector.goToVelocity(
        EndEffectorConstants.kReverseVelocity, EndEffectorConstants.kReverseVelocity);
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
