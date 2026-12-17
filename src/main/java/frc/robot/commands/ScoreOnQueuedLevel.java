/* (C) RoboLancers 2026 */
package frc.robot.commands;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.elevator.IElevator;
import frc.robot.subsystems.endEffector.EndEffectorConstants;
import frc.robot.subsystems.endEffector.IEndEffector;
import java.util.function.Supplier;

public class ScoreOnQueuedLevel extends Command {
  IElevator elevator;
  IEndEffector endEffector;
  Supplier<Distance> heightSupplier;

  public ScoreOnQueuedLevel(
      IElevator elevator, IEndEffector endEffector, Supplier<Distance> heightSupplier) {
    this.elevator = elevator;
    this.endEffector = endEffector;
    this.heightSupplier = heightSupplier;
    addRequirements(elevator, endEffector);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    elevator.setTargetHeight(heightSupplier.get());
    elevator.goToHeight(heightSupplier.get());
    endEffector.setIntakeTargetVelocity(RPM.of(0));
    endEffector.setOuttakeTargetVelocity(EndEffectorConstants.kOuttakeCarrotOuttakeMotorVelocity);
    endEffector.goToVelocity(RPM.of(0), EndEffectorConstants.kOuttakeCarrotOuttakeMotorVelocity);
  }

  @Override
  public boolean isFinished() {
    return !endEffector.gamePieceDetected();
  }

  @Override
  public void end(boolean interrupted) {
    elevator.runVolts(Volts.of(0));
    endEffector.setIntakeVoltage(Volts.of(0));
    endEffector.setOuttakeVoltage(Volts.of(0));
    endEffector.setIntakeTargetVelocity(RPM.of(0));
    endEffector.setOuttakeTargetVelocity(RPM.of(0));
  }
}
