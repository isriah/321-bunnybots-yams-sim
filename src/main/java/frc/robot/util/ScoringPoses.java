/* (C) RoboLancers 2026 */
package frc.robot.util;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import frc.robot.RobotConstants;

public class ScoringPoses {

  public static Pose2d getOvenPose() {
    return new Pose2d(
        MyAlliance.isBlue() ? Meters.of(0.4556) : Meters.of(16.082),
        Meters.of(2.6804),
        new Rotation2d(Degrees.of(90)));
  }

  public static Pose2d getCenterPantryPose() {
    return new Pose2d(
        MyAlliance.isBlue() ? Meters.of(1.5415) : Meters.of(15.009),
        Meters.of(8.0225),
        new Rotation2d(Degrees.of(270)));
  }

  public static Pose2d getFarLeftPantryPose() {
    return getCenterPantryPose()
        .plus(new Transform2d(Meters.zero(), Meters.of(-0.95504), Rotation2d.kZero));
  }

  public static Pose2d getLeftPantryPose() {
    return getCenterPantryPose()
        .plus(new Transform2d(Meters.zero(), Meters.of(-0.4775), Rotation2d.kZero));
  }

  public static Pose2d getRightPantryPose() {
    return getCenterPantryPose()
        .plus(new Transform2d(Meters.zero(), Meters.of(0.4775), Rotation2d.kZero));
  }

  public static Pose2d getFarRightPantryPose() {
    return getCenterPantryPose()
        .plus(new Transform2d(Meters.zero(), Meters.of(0.95504), Rotation2d.kZero));
  }

  public static Pose2d mirrorPose(Pose2d pose) {
    return new Pose2d(
        pose.getX(),
        RobotConstants.kFieldLayout.getFieldLength() - pose.getY(),
        pose.getRotation().unaryMinus());
  }

  public static Pose2d getAllianceBasedPose(Pose2d pose) {
    if (MyAlliance.isRed()) {
      pose = mirrorPose(pose);
    }
    return pose;
  }
}
