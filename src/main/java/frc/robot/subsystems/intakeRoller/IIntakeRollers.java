/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakeRoller;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Subsystem;

/**
 * Intake rollers API used by commands. {@link IntakeRollersReal} drives the robot hardware and
 * {@link IntakeRollersSim} is a YAMS-backed physics simulation.
 */
public interface IIntakeRollers extends Subsystem {

  void goToVelocity(AngularVelocity velocity);

  void setVoltage(Voltage volts);

  void setTargetVelocity(AngularVelocity velocity);

  void setPIDF(double kP, double kD, double kV);

  void tune(double kP, double kD, double kV, AngularVelocity targetVelocity);

  void counterReset();

  @Logged(name = "atTarget")
  boolean atTarget();

  @Logged(name = "IntakeGamePieceDetected")
  boolean gamePieceDetected();

  @Logged(name = "getVelocity")
  AngularVelocity getVelocity();

  @Logged(name = "getVoltage")
  Voltage getVoltage();

  @Logged(name = "getCurrent")
  Current getCurrent();

  @Logged(name = "IntakeTofDistance")
  Distance getIntakeTofDistanceInches();
}
