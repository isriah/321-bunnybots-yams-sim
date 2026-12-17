/* (C) RoboLancers 2026 */
package frc.robot.subsystems.endEffector.commands;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.endEffector.EndEffectorConstants;
import frc.robot.subsystems.endEffector.IEndEffector;

public class EndEffectorGoToReloadVelocities extends Command {
  IEndEffector endEffector;

  public EndEffectorGoToReloadVelocities(IEndEffector endEffector) {
    this.endEffector = endEffector;
    addRequirements(endEffector);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    endEffector.setIntakeTargetVelocity(EndEffectorConstants.kReloadIntakeMotorVelocity);
    endEffector.setOuttakeTargetVelocity(RPM.of(0));
    endEffector.goToVelocity(EndEffectorConstants.kReloadIntakeMotorVelocity, RPM.of(0));
  }

  @Override
  public boolean isFinished() {
    return endEffector.gamePieceDetected();
  }

  @Override
  public void end(boolean interupted) {
    endEffector.setIntakeTargetVelocity(RPM.of(0));
    endEffector.setOuttakeTargetVelocity(RPM.of(0));
    endEffector.setIntakeVoltage(Volts.of(0));
    endEffector.setOuttakeVoltage(Volts.of(0));
  }
}
