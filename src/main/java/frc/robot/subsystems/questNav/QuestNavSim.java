/* (C) RoboLancers 2026 */
package frc.robot.subsystems.questNav;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import java.util.function.Consumer;
import java.util.function.Supplier;

/**
 * Simulated QuestNav: a perfectly tracking, always connected Quest that reports the simulated
 * drivetrain pose. Resetting the Quest pose resets the simulated drivetrain pose, the same way
 * re-seeding the real Quest moves the pose used for alignment.
 */
public class QuestNavSim implements IQuestNav {

  private final Supplier<Pose2d> simulatedRobotPose;
  private final Consumer<Pose2d> resetSimulatedRobotPose;
  private final StructPublisher<Pose3d> latestPosePub =
      NetworkTableInstance.getDefault()
          .getStructTopic("QuestNav/RobotPosesLatest", Pose3d.struct)
          .publish();

  public QuestNavSim(
      Supplier<Pose2d> simulatedRobotPose, Consumer<Pose2d> resetSimulatedRobotPose) {
    this.simulatedRobotPose = simulatedRobotPose;
    this.resetSimulatedRobotPose = resetSimulatedRobotPose;
  }

  @Override
  public void periodic() {
    latestPosePub.set(getLatestQuestPose3d());
  }

  @Override
  public void reset3DPose(Pose3d robotPose) {
    resetSimulatedRobotPose.accept(robotPose.toPose2d());
  }

  @Override
  public void reset2DPose(Pose2d robotPose) {
    resetSimulatedRobotPose.accept(robotPose);
  }

  @Override
  public Pose3d getPoseFromSupplier(Supplier<Pose3d> bestPose) {
    return bestPose.get();
  }

  @Override
  public Pose3d getLatestQuestPose3d() {
    return new Pose3d(simulatedRobotPose.get());
  }

  @Override
  public Pose2d getLatestQuestPose2d() {
    return simulatedRobotPose.get();
  }

  @Override
  public boolean isQuestConnected() {
    return true;
  }
}
