/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakePivot;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.DegreesPerSecondPerSecond;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Mass;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

public class IntakePivotConstants {

  // CAN IDs
  public static final int kPivotLeftID = 10; // TODO: add real IDs when available
  public static final int kPivotRightID = 15;

  // Gear ratio
  public static final double kIntakePivotGearRatio = 100;

  // Current Limits
  public static final Current kIntakePivotMaxCurrentSupply = Amps.of(40);

  public static final boolean kIntakePivotCurrentLimitSupplyEnabled = true;

  public static final Current kIntakePivotMaxCurrentStator = Amps.of(40);

  public static final boolean kIntakePivotCurrentLimitStatorEnabled = true;

  // Neutral Mode
  public static final NeutralModeValue kNeutralMode = NeutralModeValue.Brake;

  // Inversion for left motor
  public static final InvertedValue kLeftMotorInversion =
      InvertedValue
          .CounterClockwise_Positive; // The motor on the ROBOT's left should be the left motor
  // (looking at it from elevator to pivot)
  // Positive is down

  // Inversion for right motor (Opposed = CounterClockwise_Negative)
  public static final InvertedValue kRightMotorInversion = InvertedValue.Clockwise_Positive;

  // Max values for PID
  // TODO: Replace these with better values
  public static final AngularVelocity kIntakePivotMaxVelocity = DegreesPerSecond.of(360);
  public static final AngularAcceleration kIntakePivotMaxAcceleration =
      DegreesPerSecondPerSecond.of(180);

  // Tolerance and thresholds for final values
  public static final Angle kPivotAngleTolerance = Degrees.of(1);
  public static final Voltage kPivotVoltageTolerance = Volts.of(1.5);
  public static final Current kPivotCurrentTolerance = Amps.of(5);

  // Homing Constants
  // Voltage applied while moving toward the hard stop
  public static final Voltage kIntakeHomingVoltage = Volts.of(4);

  // Current required to detect the hard stop
  public static final Current kIntakeHomingCurrent = Amps.of(20);

  // How long current must remain above the threshold
  public static final Time kIntakeHomingDebounceTime = Seconds.of(0.25);

  // velocity tolerance for homing (should be very low)
  public static final AngularVelocity kPivotHomingVelocityTolerance = DegreesPerSecond.of(1);

  // Pivot set-points
  public static final Angle kDownSetPoint = Degrees.of(0);
  public static final Angle kStowedSetPoint = Degrees.of(0);
  public static final Angle kOvenSetpoint = Degrees.of(0);
  public static final Angle kElevatorCollisionThreshold = Degrees.of(7);

  // ---------------------------------------------------------------------------------------------
  // Simulation only (IntakePivotSim / YAMS). None of these values affect the real robot.
  // Angles use the real robot's frame: 0 is the hard stop that homing drives into (positive
  // voltage), and the intake rotates negative away from it. Gains are in Phoenix units (volts per
  // pivot rotation / volts per pivot rotation per second).
  // ---------------------------------------------------------------------------------------------
  public static final DCMotor kSimMotors = DCMotor.getKrakenX60(2); // left + right motor
  public static final Distance kSimArmLength = Meters.of(0.35); // TODO: take from CAD
  public static final Mass kSimArmMass = Kilograms.of(3); // TODO: take from CAD
  public static final Angle kSimHomedHardStop = Degrees.of(0);
  public static final Angle kSimFarHardStop = Degrees.of(-110); // TODO: measure real travel
  public static final Angle kSimStartingAngle = Degrees.of(0);

  public static final double kSimP = 60.0;
  public static final double kSimD = 0.0;
  public static final double kSimG = 0.05; // ~m * g * L/2 through the gearbox
  public static final double kSimV = 12.0; // 12 V / free speed in pivot rotations per second
}
