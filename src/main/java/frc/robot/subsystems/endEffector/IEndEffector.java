/* (C) RoboLancers 2026 */
package frc.robot.subsystems.endEffector;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Subsystem;

/**
 * End effector API used by commands. {@link EndEffectorReal} drives the robot hardware and {@link
 * EndEffectorSim} is a YAMS-backed physics simulation.
 */
@Logged
public interface IEndEffector extends Subsystem {

  void goToVelocity(AngularVelocity intakeTargetVelocity, AngularVelocity outtakeTargetVelocity);

  void setIntakeVoltage(Voltage volts);

  void setOuttakeVoltage(Voltage volts);

  void setIntakeTargetVelocity(AngularVelocity velocity);

  void setOuttakeTargetVelocity(AngularVelocity velocity);

  void setIntakePIDF(double kP, double kD, double kV);

  void setOuttakePIDF(double kP, double kD, double kV);

  void tuneIntake(double kP, double kD, double kV, AngularVelocity targetVelocity);

  void tuneOuttake(double kP, double kD, double kV, AngularVelocity targetVelocity);

  boolean intakeAtVelocity(AngularVelocity velocity);

  boolean outtakeAtVelocity(AngularVelocity velocity);

  @Logged(name = "EndEffectorIntakeAtTargetVelocity")
  boolean intakeAtTargetVelocity();

  @Logged(name = "EndEffectorOuttakeAtTargetVelocity")
  boolean outtakeAtTargetVelocity();

  @Logged(name = "endEffectorGamePieceDetected")
  boolean gamePieceDetected();

  @Logged(name = "EndEffectorIntakeVelocity")
  AngularVelocity getIntakeVelocity();

  @Logged(name = "EndEffectorIntakeVoltage")
  Voltage getIntakeVoltage();

  @Logged(name = "EndEffectorIntakeCurrent")
  Current getIntakeCurrent();

  @Logged(name = "EndEffectorIntakeTargetVelocity")
  AngularVelocity getIntakeTargetVelocity();

  @Logged(name = "EndEfectorIntakePosition")
  Angle getIntakePosition();

  @Logged(name = "EndEffectorOuttakeVelocity")
  AngularVelocity getOuttakeVelocity();

  @Logged(name = "EndEffectorOuttakeVoltage")
  Voltage getOuttakeVoltage();

  @Logged(name = "EndEffectorOuttakeCurrent")
  Current getOuttakeCurrent();

  @Logged(name = "EndEffectorOuttakeTargetVelocity")
  AngularVelocity getOuttakeTargetVelocity();

  @Logged(name = "EndEfectorOuttakePosition")
  Angle getOuttakePosition();

  @Logged(name = "endEffectorDistance")
  double getDistance();

  @Logged(name = "endEffectorTofDistance")
  Distance getEndEffectorTofDistance();
}
