/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakeRoller.commands;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.intakeRoller.IIntakeRollers;
import frc.robot.util.TunableConstant;

public class TuneIntakeRollers extends Command {

  IIntakeRollers intakeRollers;
  TunableConstant kP = new TunableConstant("IntakeRollers/kP/", 0);
  TunableConstant kD = new TunableConstant("IntakeRollers/kD/", 0);
  TunableConstant kV = new TunableConstant("IntakeRollers/kV/", 0);
  TunableConstant targetVelocity = new TunableConstant("IntakeRollers/targetVelocity/", 0);

  public TuneIntakeRollers(IIntakeRollers intakeRollers) {
    this.intakeRollers = intakeRollers;
    addRequirements(intakeRollers);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    intakeRollers.tune(kP.get(), kD.get(), kV.get(), RPM.of(targetVelocity.get()));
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
