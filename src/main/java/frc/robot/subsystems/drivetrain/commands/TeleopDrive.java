/* (C) RoboLancers 2026 */
package frc.robot.subsystems.drivetrain.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drivetrain.IDrivetrain;
import java.util.function.DoubleSupplier;

public class TeleopDrive extends Command {

  DoubleSupplier translationX;
  DoubleSupplier translationY;
  DoubleSupplier rotation;
  IDrivetrain drivetrain;

  public TeleopDrive(
      DoubleSupplier translationX,
      DoubleSupplier translationY,
      DoubleSupplier rotation,
      IDrivetrain drivetrain) {
    this.translationX = translationX;
    this.translationY = translationY;
    this.rotation = rotation;
    this.drivetrain = drivetrain;
    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    drivetrain.teleopDrive(translationX, translationY, rotation);
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.halt();
  }
}
