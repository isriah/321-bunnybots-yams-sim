/* (C) RoboLancers 2026 */
package frc.robot.subsystems.drivetrain.commands;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drivetrain.IDrivetrain;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

public class DriveFixedHeading extends Command {

  DoubleSupplier translationX;
  DoubleSupplier translationY;
  Supplier<Rotation2d> heading;
  IDrivetrain drivetrain;

  public DriveFixedHeading(
      DoubleSupplier translationX,
      DoubleSupplier translationY,
      Supplier<Rotation2d> heading,
      IDrivetrain drivetrain) {
    this.translationX = translationX;
    this.translationY = translationY;
    this.heading = heading;
    this.drivetrain = drivetrain;
    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    drivetrain.driveFixedHeading(
        translationX.getAsDouble(), translationY.getAsDouble(), heading.get());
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
