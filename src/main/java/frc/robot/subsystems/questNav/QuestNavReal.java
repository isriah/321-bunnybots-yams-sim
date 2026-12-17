/* (C) RoboLancers 2026 */
package frc.robot.subsystems.questNav;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import gg.questnav.questnav.PoseFrame;
import gg.questnav.questnav.QuestNav;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

public class QuestNavReal implements IQuestNav {

  private final StructArrayPublisher<Pose3d> allPosesPub;
  private final StructArrayPublisher<Pose3d> acceptedPosesPub;
  private final StructArrayPublisher<Pose3d> rejectedPosesPub;
  private final StructPublisher<Pose3d> latestPosePub;

  private double lastPoseTimestamp = -1;

  private Pose3d latestQuestPose = new Pose3d();

  QuestNav questNav = new QuestNav();

  public QuestNavReal() {
    questNav.onConnected(() -> System.out.println("Quest connected!"));
    questNav.onDisconnected(() -> DriverStation.reportWarning("Quest disconnected!", false));

    questNav.onTrackingAcquired(() -> System.out.println("Quest tracking acquired!"));
    questNav.onTrackingLost(() -> DriverStation.reportWarning("Quest tracking lost!", false));

    questNav.onLowBattery(
        QuestNavConstants.batteryLowPercent,
        level -> DriverStation.reportWarning("Quest battery low: " + level + "%", false));

    questNav.onCommandSuccess(
        response ->
            System.out.println("Pose reset succeeded for command ID: " + response.getCommandId()));
    questNav.onCommandFailure(
        response ->
            DriverStation.reportError("Pose reset failed: " + response.getErrorMessage(), false));

    var netTable = NetworkTableInstance.getDefault();
    allPosesPub = netTable.getStructArrayTopic("QuestNav/RobotPoses", Pose3d.struct).publish();
    acceptedPosesPub =
        netTable.getStructArrayTopic("QuestNav/RobotPosesAccepted", Pose3d.struct).publish();
    rejectedPosesPub =
        netTable.getStructArrayTopic("QuestNav/RobotPosesRejected", Pose3d.struct).publish();
    latestPosePub = netTable.getStructTopic("QuestNav/RobotPosesLatest", Pose3d.struct).publish();

    questNav.setVersionCheckEnabled(false);
  }

  public void questPeriodic() {
    questNav.commandPeriodic();

    SmartDashboard.putBoolean("QuestNav/Connected", questNav.isConnected());
    SmartDashboard.putBoolean("QuestNav/Tracking", questNav.isTracking());
    SmartDashboard.putNumber("QuestNav/Latency", questNav.getLatency());

    questNav
        .getBatteryPercent()
        .ifPresent(
            b -> {
              SmartDashboard.putNumber("QuestNav/Battery%", b);
              if (b < QuestNavConstants.batteryCriticalPercent) {
                DriverStation.reportWarning("Quest battery CRITICAL: " + b + "%", false);
              }
            });

    questNav
        .getTrackingLostCounter()
        .ifPresent(c -> SmartDashboard.putNumber("QuestNav/TrackingLostCount", c));

    PoseFrame[] questFrames = questNav.getAllUnreadPoseFrames();
    SmartDashboard.putNumber("QuestNav/UnreadFrames", questFrames.length);

    List<Pose3d> allPoses = new ArrayList<>();
    List<Pose3d> acceptedPoses = new ArrayList<>();
    List<Pose3d> rejectedPoses = new ArrayList<>();

    for (PoseFrame questFrame : questFrames) {
      Pose3d questPose = questFrame.questPose3d();

      Pose3d robotPose = questPose.transformBy(QuestNavConstants.kRobotToQuest.inverse());

      allPoses.add(robotPose);

      if (shouldReject(robotPose)) {
        rejectedPoses.add(robotPose);
        continue;
      }

      acceptedPoses.add(robotPose);

      // if (questFrame.isTracking()) {
      // swerveDriveSubsystem.addVisionMeasurement(robotPose.toPose2d(), timestamp,
      // QuestNavConstants.QUESTNAV_STD_DEVS)
      // }

      lastPoseTimestamp = questFrame.dataTimestamp();
    }

    allPosesPub.set(allPoses.toArray(Pose3d[]::new));
    acceptedPosesPub.set(acceptedPoses.toArray(Pose3d[]::new));
    rejectedPosesPub.set(rejectedPoses.toArray(Pose3d[]::new));

    if (!allPoses.isEmpty()) {
      latestPosePub.set(allPoses.get(allPoses.size() - 1));
      latestQuestPose = allPoses.get(allPoses.size() - 1);
    }

    if (lastPoseTimestamp > 0) {
      SmartDashboard.putNumber(
          "QuestNav/TimeSinceLastPose", Timer.getTimestamp() - lastPoseTimestamp);
    }
  }

  @Override
  public void periodic() {
    questPeriodic();
  }

  private boolean shouldReject(Pose3d pose) {
    return pose.getX() < 0
        || pose.getX() > QuestNavConstants.kFieldLayout.getFieldLength()
        || pose.getY() < 0
        || pose.getY() > QuestNavConstants.kFieldLayout.getFieldWidth();
  }

  public void reset3DPose(Pose3d robotPose) {
    Pose3d questPose = robotPose.plus(QuestNavConstants.kRobotToQuest);
    questNav.setPose(questPose);
  }

  public void reset2DPose(Pose2d robotPose) {
    reset3DPose(new Pose3d(robotPose));
  }

  public Pose3d getPoseFromSupplier(Supplier<Pose3d> bestPose) {
    return bestPose.get();
  }

  public Pose3d getLatestQuestPose3d() {
    return getPoseFromSupplier(() -> latestQuestPose);
  }

  public Pose2d getLatestQuestPose2d() {
    return getLatestQuestPose3d().toPose2d();
  }

  public boolean isQuestConnected() {
    return questNav.isConnected();
  }
}
