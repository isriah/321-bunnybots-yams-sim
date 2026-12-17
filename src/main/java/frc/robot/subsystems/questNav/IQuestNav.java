/* (C) RoboLancers 2026 */
package frc.robot.subsystems.questNav;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.function.Supplier;

/**
 * QuestNav API used by commands. {@link QuestNavReal} reads the Quest headset; {@link QuestNavSim}
 * reports the simulated drivetrain pose as a perfectly tracking Quest.
 */
public interface IQuestNav extends Subsystem {

  void reset3DPose(Pose3d robotPose);

  void reset2DPose(Pose2d robotPose);

  Pose3d getPoseFromSupplier(Supplier<Pose3d> bestPose);

  Pose3d getLatestQuestPose3d();

  Pose2d getLatestQuestPose2d();

  boolean isQuestConnected();
}
