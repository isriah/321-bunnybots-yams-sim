/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakePivot;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Subsystem;

/**
 * Intake pivot API used by commands. {@link IntakePivotReal} drives the robot hardware and {@link
 * IntakePivotSim} is a YAMS-backed physics simulation.
 */
public interface IIntakePivot extends Subsystem {

  void goToAngle(Angle targetAngle);

  void setVoltage(Voltage targetVoltage);

  void resetController();

  void setTargetAngle(Angle targetAngle);

  void zeroEncoder();

  void resetHomingTimer();

  void setPIDF(double kP, double kD, double kG);

  void setContraints(AngularVelocity maxVelocity, AngularAcceleration maxAcceleration);

  void tune(
      double kP,
      double kD,
      double kG,
      AngularVelocity maxVelocity,
      AngularAcceleration maxAcceleration,
      Angle targetAngle);

  boolean atTargetAngle(Angle targetAngle);

  boolean atHomingCurrentAndVelocityThresholdForTime();

  @Logged(name = "At Homed Position")
  boolean atHomedPosition();

  @Logged(name = "AtHomingCurrentThreshold")
  boolean atHomingCurrentThreshold();

  @Logged(name = "nearHomingVelocityThreshold")
  boolean nearHomingVelocityThreshold();

  @Logged(name = "homingTimer")
  Time homingTimer();

  @Logged(name = "TargetAngle")
  Angle getTargetAngle();

  @Logged(name = "LeftPivotAngle")
  Angle getLeftAngle();

  @Logged(name = "RightPivotAngle")
  Angle getRightAngle();

  @Logged(name = "LeftPivotVelocity")
  AngularVelocity getLeftVelocity();

  @Logged(name = "RightPivotVelocity")
  AngularVelocity getRightVelocity();

  @Logged(name = "LeftPivotVoltage")
  Voltage getLeftVoltage();

  @Logged(name = "RightPivotVoltage")
  Voltage getRightVoltage();

  @Logged(name = "LeftPivotCurrent")
  Current getLeftCurrent();

  @Logged(name = "RightPivotCurrent")
  Current getRightCurrent();

  @Logged(name = "supply voltage")
  Voltage inputVoltage();

  @Logged(name = "motor voltage")
  Voltage motorVoltage();
}
