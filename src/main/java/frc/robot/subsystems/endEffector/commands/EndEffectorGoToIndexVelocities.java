/* (C) RoboLancers 2026 */
package frc.robot.subsystems.endEffector.commands;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.endEffector.EndEffectorConstants;
import frc.robot.subsystems.endEffector.IEndEffector;

public class EndEffectorGoToIndexVelocities extends Command {
  IEndEffector endEffector;

  public EndEffectorGoToIndexVelocities(IEndEffector endEffector) {
    this.endEffector = endEffector;

    addRequirements(endEffector);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    endEffector.setIntakeTargetVelocity(EndEffectorConstants.kIndexVelocity);
    endEffector.setOuttakeTargetVelocity(RPM.of(0));
    endEffector.goToVelocity(EndEffectorConstants.kIndexVelocity, RPM.of(0));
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
