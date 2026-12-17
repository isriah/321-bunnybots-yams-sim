/* (C) RoboLancers 2026 */
package frc.robot.subsystems.drivetrain.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drivetrain.DrivetrainConstants;
import frc.robot.subsystems.drivetrain.IDrivetrain;
import frc.robot.subsystems.questNav.IQuestNav;
import java.util.function.Supplier;

public class AlignToScoringPose extends Command {

  Supplier<Pose2d> targetPose;
  Supplier<Pose2d> currentPose;
  IDrivetrain drivetrain;
  IQuestNav questNav;
  Pose2d alignmentPose = new Pose2d();

  public AlignToScoringPose(
      Supplier<Pose2d> targetPose,
      Supplier<Pose2d> currentPose,
      IDrivetrain drivetrain,
      IQuestNav questnav) {
    this.targetPose = targetPose;
    this.currentPose = currentPose;
    this.drivetrain = drivetrain;
    this.questNav = questnav;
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
    if (!questNav.isQuestConnected()) {
      this.cancel();
      return;
    }
    alignmentPose = targetPose.get().plus(DrivetrainConstants.kScoringAlignmentTransform);
    drivetrain.driveToFieldPose(alignmentPose, currentPose.get());
  }

  @Override
  public boolean isFinished() {
    return drivetrain.atSetpoint(this::getAlignmentPose, currentPose);
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.halt();
  }

  private Pose2d getAlignmentPose() {
    return alignmentPose;
  }
}
