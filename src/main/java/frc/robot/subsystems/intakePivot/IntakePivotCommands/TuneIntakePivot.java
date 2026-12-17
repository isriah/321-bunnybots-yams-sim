/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakePivot.IntakePivotCommands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.DegreesPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.intakePivot.IIntakePivot;
import frc.robot.subsystems.intakePivot.IntakePivotConstants;
import frc.robot.util.TunableConstant;

public class TuneIntakePivot extends Command {

  IIntakePivot intakePivot;
  TunableConstant kP = new TunableConstant("IntakePivot/kP/", 0);
  TunableConstant kD = new TunableConstant("IntakePivot/kD/", 0);
  TunableConstant kG = new TunableConstant("IntakePivot/kG/", 0);
  TunableConstant maxVelocity =
      new TunableConstant(
          "IntakePivot/maxVelocity/",
          IntakePivotConstants.kIntakePivotMaxVelocity.in(DegreesPerSecond));
  TunableConstant maxAcceleration =
      new TunableConstant(
          "IntakePivot/maxAcceleration/",
          IntakePivotConstants.kIntakePivotMaxAcceleration.in(DegreesPerSecondPerSecond));
  TunableConstant targetAngle = new TunableConstant("IntakePivot/targetAngle/", 0);

  public TuneIntakePivot(IIntakePivot intakePivot) {
    this.intakePivot = intakePivot;
    addRequirements(intakePivot);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    intakePivot.tune(
        kP.get(),
        kD.get(),
        kG.get(),
        DegreesPerSecond.of(maxVelocity.get()),
        DegreesPerSecondPerSecond.of(maxAcceleration.get()),
        Degrees.of(targetAngle.get()));
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    intakePivot.setVoltage(Volts.of(0));
  }
}
