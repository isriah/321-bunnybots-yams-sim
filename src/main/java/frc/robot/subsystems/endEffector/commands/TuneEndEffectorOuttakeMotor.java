/* (C) RoboLancers 2026 */
package frc.robot.subsystems.endEffector.commands;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.endEffector.IEndEffector;
import frc.robot.util.TunableConstant;

public class TuneEndEffectorOuttakeMotor extends Command {

  IEndEffector endEffector;
  TunableConstant kP = new TunableConstant("EndEffector/kP/", 0);
  TunableConstant kD = new TunableConstant("EndEffector/kD/", 0);
  TunableConstant kV = new TunableConstant("EndEffector/kV/", 0);
  TunableConstant targetVelocity = new TunableConstant("EndEffector/targetVelocity/", 0);

  public TuneEndEffectorOuttakeMotor(IEndEffector endEffector) {
    this.endEffector = endEffector;
    addRequirements(endEffector);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    endEffector.tuneOuttake(kP.get(), kD.get(), kV.get(), RPM.of(targetVelocity.get()));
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
