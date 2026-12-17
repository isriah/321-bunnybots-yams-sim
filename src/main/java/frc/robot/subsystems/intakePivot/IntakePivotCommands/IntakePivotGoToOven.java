/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakePivot.IntakePivotCommands;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.elevator.IElevator;
import frc.robot.subsystems.intakePivot.IIntakePivot;
import frc.robot.subsystems.intakePivot.IntakePivotConstants;

public class IntakePivotGoToOven extends Command {
  IIntakePivot intakePivot;
  IElevator elevator;

  public IntakePivotGoToOven(IIntakePivot intakePivot, IElevator elevator) {
    this.intakePivot = intakePivot;
    this.elevator = elevator;
    addRequirements(intakePivot);
  }

  @Override
  public void initialize() {
    intakePivot.resetController();
  }

  @Override
  public void execute() {
    if (!elevator.inPivotCollisionZone()) {
      intakePivot.setTargetAngle(IntakePivotConstants.kOvenSetpoint); // Set the target angle
      intakePivot.goToAngle(IntakePivotConstants.kOvenSetpoint); // Go to the target angle
    } else {
      intakePivot.setVoltage(Volts.of(0));
    }
  }

  @Override
  public boolean isFinished() {
    return intakePivot.atTargetAngle(IntakePivotConstants.kOvenSetpoint);
  }

  @Override
  public void end(boolean interrupted) {
    intakePivot.setVoltage(
        Volts.of(0)); // Set the motor voltage to the target voltage (which is 0) :)
  }
}
