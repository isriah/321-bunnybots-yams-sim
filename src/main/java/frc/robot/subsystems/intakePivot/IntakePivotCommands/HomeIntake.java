/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakePivot.IntakePivotCommands;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.elevator.IElevator;
import frc.robot.subsystems.intakePivot.IIntakePivot;
import frc.robot.subsystems.intakePivot.IntakePivotConstants;

public class HomeIntake extends Command {
  IIntakePivot intakePivot;
  IElevator elevator;

  public HomeIntake(IIntakePivot intakePivot, IElevator elevator) {
    this.intakePivot = intakePivot;
    this.elevator = elevator;
    addRequirements(intakePivot);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    if (!elevator.inPivotCollisionZone()) {
      intakePivot.setVoltage(
          IntakePivotConstants
              .kIntakeHomingVoltage); // Set a small voltage to drive the pivot towards the hard
      // stop
    }
  }

  @Override
  public boolean isFinished() {
    return intakePivot.atHomedPosition(); // Returns true only when the debouncing time
    // is reached
  }

  @Override
  public void end(boolean interrupted) {
    if (!interrupted) {
      intakePivot.zeroEncoder();
    } // Zero the encoder
    intakePivot.setVoltage(Volts.of(0)); // Stop the motor
  }
}
