/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakePivot.IntakePivotCommands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.elevator.IElevator;
import frc.robot.subsystems.intakePivot.IIntakePivot;
import frc.robot.subsystems.intakePivot.IntakePivotConstants;
import java.util.function.Supplier;

public class IntakePivotGoToAngle extends Command {
  IIntakePivot intakePivot;
  IElevator elevator;
  Supplier<Angle> angleSupplier;

  public IntakePivotGoToAngle(
      IIntakePivot intakePivot, IElevator elevator, Supplier<Angle> angleSupplier) {
    this.intakePivot = intakePivot;
    this.elevator = elevator;
    this.angleSupplier = angleSupplier;
    addRequirements(intakePivot);
  }

  @Override
  public void initialize() {
    intakePivot.resetController();
  }

  @Override
  public void execute() {
    if (!elevator.inPivotCollisionZone()
        || (intakePivot.getLeftAngle().in(Degrees)
                <= IntakePivotConstants.kElevatorCollisionThreshold.in(Degrees)
            && angleSupplier.get().in(Degrees)
                <= IntakePivotConstants.kElevatorCollisionThreshold.in(Degrees))) {
      intakePivot.setTargetAngle(angleSupplier.get()); // Set the target angle
      intakePivot.goToAngle(angleSupplier.get()); // Go to the target angle
    } else {
      intakePivot.setVoltage(Volts.of(0));
    }
  }

  @Override
  public boolean isFinished() {
    return intakePivot.atTargetAngle(angleSupplier.get());
  }

  @Override
  public void end(boolean interrupted) {
    intakePivot.setVoltage(
        Volts.of(0)); // Set the motor voltage to the target voltage (which is 0) :)
  }
}
