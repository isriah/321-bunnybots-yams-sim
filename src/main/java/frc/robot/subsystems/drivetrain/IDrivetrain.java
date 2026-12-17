/* (C) RoboLancers 2026 */
package frc.robot.subsystems.drivetrain;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.pathplanner.lib.util.DriveFeedforwards;
import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Drivetrain API used by commands. {@link DrivetrainReal} drives the CTRE swerve hardware and
 * {@link DrivetrainSim} runs the same swerve code against CTRE's built-in swerve physics sim.
 */
public interface IDrivetrain extends Subsystem {

  void resetControllers(Supplier<Pose2d> currentPose, ChassisSpeeds speeds);

  boolean atTranslationSetpoint(Supplier<Pose2d> setpoint, Supplier<Pose2d> currentPose);

  boolean atRotationSetpoint(Supplier<Pose2d> setpoint, Supplier<Pose2d> currentPose);

  boolean atSetpoint(Supplier<Pose2d> setpoint, Supplier<Pose2d> currentPose);

  ChassisSpeeds updateSpeedsAtSetpoint(
      ChassisSpeeds speeds, Supplier<Pose2d> setpoint, Supplier<Pose2d> currentPose);

  void teleopDrive(
      DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier rotation);

  void driveFieldCentric(
      DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier rotation);

  void halt();

  void driveRobotCentric(
      double translationX, double translationY, double rotation, DriveFeedforwards feedforwards);

  void driveRobotRelative(ChassisSpeeds speeds, DriveFeedforwards feedforwards);

  void driveToFieldPose(Pose2d pose, Pose2d currentPose);

  void driveFixedHeading(double translationX, double translationY, Rotation2d rotation);

  void addVisionMeasurement(
      Pose2d visionRobotPose, double timeStampSeconds, Matrix<N3, N1> standardDeviations);

  void resetPose(Pose2d pose);

  Pigeon2 getPigeon2();

  @Logged(name = "Measured Module States")
  SwerveModuleState[] getMeasuredModuleStates();

  @Logged(name = "Measured Module Positions")
  SwerveModulePosition[] getModulePositions();

  @Logged(name = "Target Module States")
  SwerveModuleState[] getTargetModuleStates();

  @Logged(name = "Measured Robot Pose")
  Pose2d getPose();

  @Logged(name = "Measured Robot Relative Chassis Speeds")
  ChassisSpeeds getChassisSpeeds();

  @Logged(name = "Measured Heading Radians")
  Rotation2d getHeading();
}
