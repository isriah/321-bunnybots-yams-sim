/* (C) RoboLancers 2026 */
package frc.robot.subsystems.elevator.commands;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.elevator.IElevator;
import frc.robot.util.TunableConstant;

public class TuneElevator extends Command {

  IElevator elevator;
  TunableConstant kP = new TunableConstant("Elevator/kP/", 0);
  TunableConstant kD = new TunableConstant("Elevator/kD/", 0);
  TunableConstant kG = new TunableConstant("Elevator/kG/", 0);
  TunableConstant targetHeight = new TunableConstant("Elevator/targetHeight/", 0);

  public TuneElevator(IElevator elevator) {
    this.elevator = elevator;
    addRequirements(elevator);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    elevator.tune(kP.get(), kD.get(), kG.get(), Meters.of(targetHeight.get()));
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    elevator.runVolts(Volts.of(0));
  }
}
