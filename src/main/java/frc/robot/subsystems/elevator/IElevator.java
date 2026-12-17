/* (C) RoboLancers 2026 */
package frc.robot.subsystems.elevator;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Subsystem;

/**
 * Elevator API used by commands. {@link ElevatorReal} drives the robot hardware and {@link
 * ElevatorSim} is a YAMS-backed physics simulation.
 */
@Logged
public interface IElevator extends Subsystem {

  void goToHeight(Distance targetHeight);

  void runVolts(Voltage volts);

  void resetController();

  void setTargetHeight(Distance height);

  void setPIDF(double kP, double kD, double kG);

  void tune(double kP, double kD, double kG, Distance targetHeight);

  /** Re-zeroes the encoder at the top hard stop (where homing ends). */
  void zeroElevator();

  void updateZeroedHeight();

  void updateHomedState();

  boolean getHomedState();

  boolean atHeight(Distance targetDistance);

  @Logged(name = "atHomedPosition")
  boolean atHomedPosition();

  @Logged(name = "InPivotCollisionZone")
  boolean inPivotCollisionZone();

  @Logged(name = "getHeight")
  Distance getHeight();

  @Logged(name = "velocity")
  LinearVelocity getVelocity();

  @Logged(name = "acceleration")
  LinearAcceleration getAcceleration();

  @Logged(name = "elevatorLeftPitch")
  Angle getLeftAngle();

  @Logged(name = "elevatorRightPitch")
  Angle getRightAngle();

  @Logged(name = "elevatorLeftVoltage")
  Voltage getLeftVoltage();

  @Logged(name = "elevatorRightVoltage")
  Voltage getRightVoltage();

  @Logged(name = "elevatorLeftCurrent")
  Current getLeftCurrent();

  @Logged(name = "elevatorRightCurrent")
  Current getRightCurrent();
}
