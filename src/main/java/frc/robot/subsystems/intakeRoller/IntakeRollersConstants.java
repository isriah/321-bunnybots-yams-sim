/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakeRoller;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.DegreesPerSecondPerSecond;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Milliseconds;
import static edu.wpi.first.units.Units.RPM;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.units.measure.Time;

public class IntakeRollersConstants {
  // IR = intake roller
  // piv = pivot

  // gear ratio 16:46
  public static final double kGearRatio = 0.327;

  public static final int kIRMotorID = 9;
  public static final int kTofSensorID = 17;
  // power limits
  public static final Current kSupplyCurrentLimit = Amps.of(40);
  public static final Current kStatorCurrentLimit = Amps.of(40);
  public static final boolean kSupplyLimitEnabled = true;
  public static final boolean kStatorLimitEnabled = true;

  // motor outputs
  public static final NeutralModeValue kNeutralMode = NeutralModeValue.Brake;
  public static final InvertedValue kInvertedValue = InvertedValue.Clockwise_Positive;

  // constraints
  public static final AngularVelocity kVelocityTolerance = RPM.of(25);
  public static final AngularVelocity kMaxVelocity = RPM.of(2000);
  public static final AngularAcceleration kMaxAcceleration = DegreesPerSecondPerSecond.of(48000);

  // intake and outtake velocities
  public static final AngularVelocity kIntakeVelocity = RPM.of(800);
  public static final AngularVelocity kOuttakeVelocity = RPM.of(-1000);

  // ToF sensors
  public static final Time kRangingSampleTime = Milliseconds.of(24.0);
  public static final Distance kMinDistanceForDetection = Inches.of(4.25);

  // ---------------------------------------------------------------------------------------------
  // Simulation only (IntakeRollersSim / YAMS). None of these values affect the real robot.
  // Gains are in Phoenix units (volts per mechanism rotation per second).
  // ---------------------------------------------------------------------------------------------
  public static final DCMotor kSimMotor = DCMotor.getKrakenX60(1);
  public static final Distance kSimRollerDiameter = Inches.of(2); // TODO: take from CAD
  public static final MomentOfInertia kSimRollerMOI = KilogramSquareMeters.of(0.001);

  public static final double kSimP = 0.05;
  public static final double kSimV = 0.12 * kGearRatio; // 12 V / free speed
}
