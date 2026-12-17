/* (C) RoboLancers 2026 */
package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Mass;
import edu.wpi.first.units.measure.Voltage;

public class ElevatorConstants {

  public static final Current kMaxCurrent = Amps.of(40);

  public static final Current kSupplyCurrentLimit = Amps.of(40);
  public static final boolean kSupplyLimitEnabled = true;

  public static final Current kStatorCurrentLimit = Amps.of(40);
  public static final boolean kStatorLimitEnabled = true;

  // Placeholder values
  public static final int kElevatorLeftMotorID = 11;
  public static final int kElevatorRightMotorID = 12;

  // 9:1
  public static final double kElevatorGearRatio = 9.0;
  public static final Distance kTargetDistanceTolerance = Inches.of(1);
  public static final Angle kTargetAngleTolerance = Degrees.of(1.5);

  public static final InvertedValue kLeftInversion = InvertedValue.Clockwise_Positive;
  public static final InvertedValue kRightInversion = InvertedValue.CounterClockwise_Positive;

  public static final NeutralModeValue kNeutralModeValue = NeutralModeValue.Brake;

  public static final LinearVelocity kMaxVelocity = MetersPerSecond.of(2);
  public static final LinearAcceleration kMaxAcceleration = MetersPerSecondPerSecond.of(6);

  public static final Distance kShelveLevelOne = Meters.of(1.05);
  public static final Distance kShelveLevelTwo = Meters.of(1.41);
  public static final Distance kShelveLevelThree = Meters.of(1.67);
  public static final Distance kOvenLevel = Meters.of(0.24);
  public static final Distance kIndexHeight = Meters.of(0.15);
  public static final Distance kHoverHeight = Meters.of(0.72);

  public static final Voltage kHomingVoltage = Volts.of(2);
  public static final Current kHomingCurrentThreshold = Amps.of(15);
  public static final LinearVelocity kHomingVelocityThreshold = MetersPerSecond.of(0.2);
  public static final Distance kMotorPulleyRadius = Meters.of(0.0306);

  public static final Distance kDefaultHeight = Meters.of(0.15);
  public static final Distance kMaxHeight = Meters.of(1.674);
  public static final Angle kDefaultAngle = Degrees.of(0);
  public static final Distance kStartingHeight = Meters.of(0.6); // TODO: find value

  // ---------------------------------------------------------------------------------------------
  // Simulation only (ElevatorSim / YAMS). None of these values affect the real robot.
  // YAMS hands closed-loop gains to the TalonFX's onboard Motion Magic, so they are in Phoenix
  // units: volts per drum rotation (one rotation = 2 * pi * kMotorPulleyRadius ~= 0.192 m).
  // ---------------------------------------------------------------------------------------------
  public static final DCMotor kSimMotors = DCMotor.getKrakenX60(2); // left + right motor
  public static final Mass kSimCarriageMass = Kilograms.of(8); // TODO: take from CAD
  public static final Distance kSimMinHeight = Meters.of(0);

  public static final double kSimP = 8.0; // ~40 V/m, matching the real kP
  public static final double kSimD = 0.0;
  public static final double kSimG = 0.25;
  public static final double kSimV = 1.08; // 12 V / free speed in drum rotations per second
}
