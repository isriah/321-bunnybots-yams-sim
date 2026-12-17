/* (C) RoboLancers 2026 */
package frc.robot.subsystems.endEffector;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.DegreesPerSecondPerSecond;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Millimeters;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Seconds;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.units.measure.Time;

public class EndEffectorConstants {
  public static final int kOuttakeMotorID = 13;
  public static final int kIntakeMotorID = 14;
  public static final int kDistanceSensorID = 16;

  public static final Current kSupplyCurrentLimit = Amps.of(40);
  public static final boolean kSupplyCurrentEnabled = true;
  public static final Current kStatorCurrentLimit = Amps.of(40);
  public static final boolean kStatorCurrentEnabled = true;

  public static final InvertedValue kOuttakeInversion = InvertedValue.CounterClockwise_Positive;
  public static final InvertedValue kIntakeInversion = InvertedValue.CounterClockwise_Positive;
  public static final NeutralModeValue kOuttakeNeutralMode = NeutralModeValue.Coast;
  public static final NeutralModeValue kIntakeNeutralMode = NeutralModeValue.Brake;

  public static final double kEndEffectorOuttakeMotorRatio = 2;
  public static final double kEndEffectorIntakeMotorRatio = 0.33;

  public static final AngularVelocity kMaxVelocity = DegreesPerSecond.of(0);
  public static final AngularAcceleration kMaxAcceleration = DegreesPerSecondPerSecond.of(0);

  public static final AngularVelocity kReloadIntakeMotorVelocity = RPM.of(900);
  public static final AngularVelocity kReloadOuttakeMotorVelocity = RPM.of(0);
  public static final AngularVelocity kOuttakeCarrotIntakeMotorVelocity = RPM.of(900);
  public static final AngularVelocity kOuttakeCarrotOuttakeMotorVelocity = RPM.of(1000);
  public static final AngularVelocity kIndexVelocity = RPM.of(900);
  public static final AngularVelocity kReverseVelocity = RPM.of(-900);

  public static final Distance kDetectionRange = Millimeters.of(100);
  public static final double kVelocityTolerance = 20;

  public static final Time kReloadCycle = Seconds.of(1);

  // ---------------------------------------------------------------------------------------------
  // Simulation only (EndEffectorSim / YAMS). None of these values affect the real robot.
  // Gains are in Phoenix units (volts per mechanism rotation per second).
  // ---------------------------------------------------------------------------------------------
  public static final DCMotor kSimMotor = DCMotor.getKrakenX60(1);
  public static final Distance kSimRollerDiameter = Inches.of(2); // TODO: take from CAD
  public static final MomentOfInertia kSimRollerMOI = KilogramSquareMeters.of(0.0005);

  public static final double kSimIntakeP = 0.05;
  public static final double kSimIntakeV = 0.12 * kEndEffectorIntakeMotorRatio; // 12 V / free speed
  public static final double kSimOuttakeP = 0.05;
  public static final double kSimOuttakeV = 0.12 * kEndEffectorOuttakeMotorRatio;
}
