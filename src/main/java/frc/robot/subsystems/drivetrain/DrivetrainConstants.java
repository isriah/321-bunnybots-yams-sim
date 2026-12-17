/* (C) RoboLancers 2026 */
package frc.robot.subsystems.drivetrain;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.RobotBase;

public class DrivetrainConstants {

  public record AutoPID(double kP, double kI, double kD) {}

  public static final AutoPID kTranslationPID = new AutoPID(6.328, 0, 0.01);

  public static final Constraints kTranslationConstraints = new Constraints(4.5, 5);

  public static final AutoPID kRotationPID = new AutoPID(3.14, 0, 0);

  public static final Constraints kRotationConstraints =
      RobotBase.isReal() ? new Constraints(6 * Math.PI, 12) : new Constraints(2 * Math.PI, 8);

  public static final double kHeadingDeadband = 0.1;

  public static final Distance kSetpointTranslationTolerance = Meters.of(0.01);

  public static final Angle kSetpointRotationTolerance = Degrees.of(2);

  public static final double kDriveDeadband = 0.22;

  public static final Transform2d kAlignmentTransform =
      new Transform2d(Inches.of(15.5), Inches.of(0), Rotation2d.k180deg);

  public static final Transform2d kScoringAlignmentTransform =
      new Transform2d(Inches.of(15.5), Inches.of(0), Rotation2d.kZero);

  public static final AngularVelocity kMaxAngularVelocity = RadiansPerSecond.of(6);
  public static final AngularVelocity kSlowModeMaxAngularVelocity = RadiansPerSecond.of(2);
  public static final LinearVelocity kMaxLinearVelocity = MetersPerSecond.of(5.0);
  public static final LinearVelocity kSlowModeMaxLinearVelocity = MetersPerSecond.of(1.5);

  /** How often the CTRE swerve physics model is stepped in simulation (CTRE recommends 4-5 ms). */
  public static final Time kSimLoopPeriod = Seconds.of(0.004);
}
