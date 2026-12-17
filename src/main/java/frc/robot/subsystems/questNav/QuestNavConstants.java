/* (C) RoboLancers 2026 */
package frc.robot.subsystems.questNav;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;

public class QuestNavConstants {
  public static final Transform3d kRobotToQuest =
      new Transform3d(0.3, 0.0, 0.5, new Rotation3d()); // arbitrary values for now

  // Matrix<N3, N1> QUESTNAV_STD_DEVS = VecBuilder.fill(0.02, 0.02, 0.0872665); // x and y position
  // trust (20mm), and rotation trust (5 degrees)

  public static final AprilTagFieldLayout kFieldLayout =
      AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);

  public static final int batteryLowPercent = 20;
  public static final int batteryCriticalPercent = 10;
}
