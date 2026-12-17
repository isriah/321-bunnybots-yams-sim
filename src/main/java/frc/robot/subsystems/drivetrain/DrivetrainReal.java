/* (C) RoboLancers 2026 */
package frc.robot.subsystems.drivetrain;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Seconds;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.util.DriveFeedforwards;
import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import frc.robot.RobotConstants;
import frc.robot.util.MyAlliance;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

public class DrivetrainReal extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder>
    implements IDrivetrain {

  private SwerveRequest.FieldCentric fieldCentricRequest =
      new SwerveRequest.FieldCentric()
          .withDriveRequestType(DriveRequestType.Velocity)
          .withDesaturateWheelSpeeds(true);

  private SwerveRequest.ApplyRobotSpeeds robotCentricRequest =
      new SwerveRequest.ApplyRobotSpeeds()
          .withDriveRequestType(DriveRequestType.Velocity)
          .withDesaturateWheelSpeeds(true);

  private final SwerveRequest.FieldCentricFacingAngle fieldCentricFacingAngleRequest =
      new SwerveRequest.FieldCentricFacingAngle()
          .withDriveRequestType(DriveRequestType.Velocity)
          .withDesaturateWheelSpeeds(true)
          .withHeadingPID(
              DrivetrainConstants.kRotationPID.kP(),
              DrivetrainConstants.kRotationPID.kI(),
              DrivetrainConstants.kRotationPID.kD())
          .withRotationalDeadband(DrivetrainConstants.kHeadingDeadband);

  public ProfiledPIDController xPositionController =
      new ProfiledPIDController(
          DrivetrainConstants.kTranslationPID.kP(),
          DrivetrainConstants.kTranslationPID.kI(),
          DrivetrainConstants.kTranslationPID.kD(),
          DrivetrainConstants.kTranslationConstraints);

  public ProfiledPIDController yPositionController =
      new ProfiledPIDController(
          DrivetrainConstants.kTranslationPID.kP(),
          DrivetrainConstants.kTranslationPID.kI(),
          DrivetrainConstants.kTranslationPID.kD(),
          DrivetrainConstants.kTranslationConstraints);

  public ProfiledPIDController thetaPositionController =
      new ProfiledPIDController(
          DrivetrainConstants.kRotationPID.kP(),
          DrivetrainConstants.kRotationPID.kI(),
          DrivetrainConstants.kRotationPID.kD(),
          DrivetrainConstants.kRotationConstraints);

  public DrivetrainReal(
      SwerveDrivetrainConstants drivetrainConstants, SwerveModuleConstants<?, ?, ?>... modules) {
    // create CTRE Swervedrivetrain
    super(TalonFX::new, TalonFX::new, CANcoder::new, drivetrainConstants, modules);
    configNeutralMode(NeutralModeValue.Brake);
    thetaPositionController.enableContinuousInput(-Math.PI, Math.PI);

    RobotConfig config = null;
    try {
      config = RobotConfig.fromGUISettings();
    } catch (Exception e) {
      // Handle exception as needed
      e.printStackTrace();
    }

    AutoBuilder.configure(
        this::getPose, // Robot pose supplier
        this::resetPose, // Method to reset odometry (will be called if your auto has a starting
        // pose)
        this::getChassisSpeeds, // ChassisSpeeds supplier. MUST BE ROBOT RELATIVE
        this::driveRobotRelative, // Method that will drive the robot given ROBOT RELATIVE
        // ChassisSpeeds. Also optionally outputs individual module feedforwards
        ppHolonomicDriveController,
        config, // The robot configuration
        MyAlliance::isRed, // Red alliance means flip the direction
        this // Reference to this subsystem to set requirements
        );
  }

  public void resetControllers(Supplier<Pose2d> currentPose, ChassisSpeeds speeds) {
    xPositionController.reset(currentPose.get().getTranslation().getX(), speeds.vxMetersPerSecond);

    yPositionController.reset(currentPose.get().getTranslation().getY(), speeds.vyMetersPerSecond);

    thetaPositionController.reset(
        currentPose.get().getRotation().getRadians(), speeds.omegaRadiansPerSecond);
  }

  public boolean atTranslationSetpoint(Supplier<Pose2d> setpoint, Supplier<Pose2d> currentPose) {
    return (currentPose.get().getTranslation().getDistance(setpoint.get().getTranslation())
        < DrivetrainConstants.kSetpointTranslationTolerance.in(Meters));
  }

  public boolean atRotationSetpoint(Supplier<Pose2d> setpoint, Supplier<Pose2d> currentPose) {
    return (Math.abs(
            currentPose.get().getRotation().minus(setpoint.get().getRotation()).getDegrees())
        < DrivetrainConstants.kSetpointRotationTolerance.in(Degrees));
  }

  public boolean atSetpoint(Supplier<Pose2d> setpoint, Supplier<Pose2d> currentPose) {
    return atTranslationSetpoint(setpoint, currentPose)
        && atRotationSetpoint(setpoint, currentPose);
  }

  public ChassisSpeeds updateSpeedsAtSetpoint(
      ChassisSpeeds speeds, Supplier<Pose2d> setpoint, Supplier<Pose2d> currentPose) {
    if (atTranslationSetpoint(setpoint, currentPose)) {
      speeds = new ChassisSpeeds(0, 0, speeds.omegaRadiansPerSecond);
    }
    if (atRotationSetpoint(setpoint, currentPose)) {
      speeds = new ChassisSpeeds(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, 0);
    }
    return speeds;
  }

  public void teleopDrive(
      DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier rotation) {
    var speeds =
        ChassisSpeeds.discretize(
            translationX.getAsDouble(),
            translationY.getAsDouble(),
            rotation.getAsDouble(),
            RobotConstants.kRobotLoopPeriod.in(Seconds));

    setControl(
        fieldCentricRequest
            .withVelocityX(speeds.vxMetersPerSecond)
            .withVelocityY(speeds.vyMetersPerSecond)
            .withRotationalRate(speeds.omegaRadiansPerSecond)
            .withForwardPerspective(ForwardPerspectiveValue.OperatorPerspective));
  }

  public void driveFieldCentric(
      DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier rotation) {
    var speeds =
        ChassisSpeeds.discretize(
            translationX.getAsDouble(),
            translationY.getAsDouble(),
            rotation.getAsDouble(),
            RobotConstants.kRobotLoopPeriod.in(Seconds));

    setControl(
        fieldCentricRequest
            .withVelocityX(speeds.vxMetersPerSecond)
            .withVelocityY(speeds.vyMetersPerSecond)
            .withRotationalRate(speeds.omegaRadiansPerSecond));
  }

  public void halt() {
    driveRobotCentric(0, 0, 0, DriveFeedforwards.zeros(4));
  }

  public void driveRobotCentric(
      double translationX, double translationY, double rotation, DriveFeedforwards feedforwards) {

    var speeds = new ChassisSpeeds(translationX, translationY, rotation);

    setControl(
        robotCentricRequest
            .withSpeeds(speeds)
            .withDriveRequestType(DriveRequestType.Velocity)
            .withWheelForceFeedforwardsX(feedforwards.robotRelativeForcesXNewtons())
            .withWheelForceFeedforwardsY(feedforwards.robotRelativeForcesYNewtons()));
  }

  public void driveRobotRelative(ChassisSpeeds speeds, DriveFeedforwards feedforwards) {

    setControl(
        robotCentricRequest
            .withSpeeds(speeds)
            .withDriveRequestType(DriveRequestType.Velocity)
            .withWheelForceFeedforwardsX(feedforwards.robotRelativeForcesXNewtons())
            .withWheelForceFeedforwardsY(feedforwards.robotRelativeForcesYNewtons()));
  }

  public void driveToFieldPose(Pose2d pose, Pose2d currentPose) {

    ChassisSpeeds targetSpeeds =
        ChassisSpeeds.discretize(
            xPositionController.calculate(currentPose.getX(), pose.getX()),
            yPositionController.calculate(currentPose.getY(), pose.getY()),
            thetaPositionController.calculate(
                currentPose.getRotation().getRadians(), pose.getRotation().getRadians()),
            RobotConstants.kRobotLoopPeriod.in(Seconds));

    targetSpeeds = updateSpeedsAtSetpoint(targetSpeeds, () -> pose, () -> currentPose);

    setControl(
        fieldCentricRequest
            .withDriveRequestType(DriveRequestType.Velocity)
            .withVelocityX(targetSpeeds.vxMetersPerSecond)
            .withVelocityY(targetSpeeds.vyMetersPerSecond)
            .withRotationalRate(targetSpeeds.omegaRadiansPerSecond)
            .withForwardPerspective(ForwardPerspectiveValue.BlueAlliance));
  }

  public void driveFixedHeading(double translationX, double translationY, Rotation2d rotation) {
    var speeds =
        ChassisSpeeds.discretize(
            translationX, translationY, 0, RobotConstants.kRobotLoopPeriod.in(Seconds));

    setControl(
        fieldCentricFacingAngleRequest
            .withDriveRequestType(DriveRequestType.Velocity)
            .withVelocityX(speeds.vxMetersPerSecond)
            .withVelocityY(speeds.vyMetersPerSecond)
            .withTargetDirection(
                MyAlliance.isRed() ? rotation.plus(Rotation2d.fromDegrees(180)) : rotation)
            .withForwardPerspective(ForwardPerspectiveValue.OperatorPerspective));
  }

  @Logged(name = "Measured Module States")
  public SwerveModuleState[] getMeasuredModuleStates() {
    return super.getState().ModuleStates;
  }

  @Logged(name = "Measured Module Positions")
  public SwerveModulePosition[] getModulePositions() {
    return super.getState().ModulePositions;
  }

  @Logged(name = "Target Module States")
  public SwerveModuleState[] getTargetModuleStates() {
    return super.getState().ModuleTargets;
  }

  @Logged(name = "Measured Robot Pose")
  public Pose2d getPose() {
    return super.getState().Pose;
  }

  @Logged(name = "Measured Robot Relative Chassis Speeds")
  public ChassisSpeeds getChassisSpeeds() {
    return super.getState().Speeds;
  }

  @Logged(name = "Measured Heading Radians")
  public Rotation2d getHeading() {
    return new Rotation2d(super.getPigeon2().getYaw().getValue().in(Radians));
  }

  @Logged(name = "Drivetrain Pose Field")
  public Field2d poseField = new Field2d();

  public void addVisionMeasurement(
      Pose2d visionRobotPose, double timeStampSeconds, Matrix<N3, N1> standardDeviations) {
    super.addVisionMeasurement(
        visionRobotPose, Utils.fpgaToCurrentTime(timeStampSeconds), standardDeviations);
  }

  private PPHolonomicDriveController ppHolonomicDriveController =
      new PPHolonomicDriveController(
          new PIDConstants(5.0, 0.0, 0.0), // Translation PID constants
          new PIDConstants(5.0, 0.0, 0.0) // Rotation PID constants
          );

  private boolean hasAppliedOperatorPerspective;

  @Override
  public void periodic() {
    poseField.setRobotPose(getPose());

    if (!hasAppliedOperatorPerspective || DriverStation.isDisabled()) {
      DriverStation.getAlliance()
          .ifPresent(
              allianceColor -> {
                setOperatorPerspectiveForward(
                    MyAlliance.isBlue() ? Rotation2d.kZero : Rotation2d.k180deg);
              });
      hasAppliedOperatorPerspective = true;
    }
  }
}
