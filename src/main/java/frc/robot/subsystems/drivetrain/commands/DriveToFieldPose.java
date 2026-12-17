/* (C) RoboLancers 2026 */
package frc.robot.subsystems.drivetrain.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drivetrain.IDrivetrain;
import java.util.function.Supplier;

public class DriveToFieldPose extends Command {

  Supplier<Pose2d> targetPose;
  Supplier<Pose2d> currentPose;
  IDrivetrain drivetrain;

  public DriveToFieldPose(
      Supplier<Pose2d> targetPose, Supplier<Pose2d> currentPose, IDrivetrain drivetrain) {
    this.targetPose = targetPose;
    this.currentPose = currentPose;
    this.drivetrain = drivetrain;
    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
    ChassisSpeeds speeds =
        ChassisSpeeds.fromRobotRelativeSpeeds(
            drivetrain.getChassisSpeeds(), currentPose.get().getRotation());
    drivetrain.resetControllers(currentPose, speeds);
  }

  @Override
  public void execute() {
    drivetrain.driveToFieldPose(targetPose.get(), currentPose.get());
  }

  @Override
  public boolean isFinished() {
    return drivetrain.atSetpoint(targetPose, currentPose);
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.halt();
  }
}
