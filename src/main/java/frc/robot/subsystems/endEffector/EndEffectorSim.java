/* (C) RoboLancers 2026 */
package frc.robot.subsystems.endEffector;

import static edu.wpi.first.units.Units.Millimeters;
import static edu.wpi.first.units.Units.RPM;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.BooleanSupplier;
import yams.mechanisms.config.FlyWheelConfig;
import yams.mechanisms.velocity.FlyWheel;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;
import yams.motorcontrollers.remote.TalonFXWrapper;

/**
 * Simulated end effector: the intake (indexer) and outtake motors are each a YAMS {@link FlyWheel}.
 * The Time of Flight sensor is replaced by {@code gamePieceSensor} (see {@link
 * frc.robot.sim.CarrotSim}).
 */
public class EndEffectorSim extends SubsystemBase implements IEndEffector {

  private static final Distance kSensorRangeWithCarrot = Millimeters.of(20);
  private static final Distance kSensorRangeEmpty = Millimeters.of(300);

  private final SmartMotorController intakeMotor;
  private final SmartMotorController outtakeMotor;
  private final FlyWheel intakeRoller;
  private final FlyWheel outtakeRoller;
  private final BooleanSupplier gamePieceSensor;

  private AngularVelocity intakeTargetVelocity = RPM.of(0);
  private AngularVelocity outtakeTargetVelocity = RPM.of(0);

  public EndEffectorSim(BooleanSupplier gamePieceSensor) {
    this.gamePieceSensor = gamePieceSensor;

    intakeMotor =
        new TalonFXWrapper(
            new TalonFX(EndEffectorConstants.kIntakeMotorID),
            EndEffectorConstants.kSimMotor,
            rollerConfig(
                "EndEffectorIntakeMotor",
                EndEffectorConstants.kEndEffectorIntakeMotorRatio,
                EndEffectorConstants.kSimIntakeP,
                EndEffectorConstants.kSimIntakeV,
                EndEffectorConstants.kIntakeNeutralMode == NeutralModeValue.Brake));
    outtakeMotor =
        new TalonFXWrapper(
            new TalonFX(EndEffectorConstants.kOuttakeMotorID),
            EndEffectorConstants.kSimMotor,
            rollerConfig(
                "EndEffectorOuttakeMotor",
                EndEffectorConstants.kEndEffectorOuttakeMotorRatio,
                EndEffectorConstants.kSimOuttakeP,
                EndEffectorConstants.kSimOuttakeV,
                EndEffectorConstants.kOuttakeNeutralMode == NeutralModeValue.Brake));

    intakeRoller = new FlyWheel(flyWheelConfig("EndEffectorIntake"), intakeMotor);
    outtakeRoller = new FlyWheel(flyWheelConfig("EndEffectorOuttake"), outtakeMotor);
  }

  private SmartMotorControllerConfig rollerConfig(
      String name, double gearRatio, double kP, double kV, boolean brake) {
    return new SmartMotorControllerConfig(this)
        .withControlMode(ControlMode.CLOSED_LOOP)
        .withClosedLoopController(kP, 0, 0)
        .withFeedforward(new SimpleMotorFeedforward(0, kV))
        .withGearing(gearRatio)
        .withMomentOfInertia(EndEffectorConstants.kSimRollerMOI)
        .withIdleMode(brake ? MotorMode.BRAKE : MotorMode.COAST)
        .withStatorCurrentLimit(EndEffectorConstants.kStatorCurrentLimit)
        .withTelemetry(name, TelemetryVerbosity.HIGH);
  }

  private static FlyWheelConfig flyWheelConfig(String name) {
    return new FlyWheelConfig()
        .withDiameter(EndEffectorConstants.kSimRollerDiameter)
        .withTelemetry(name, TelemetryVerbosity.HIGH);
  }

  @Override
  public void goToVelocity(
      AngularVelocity intakeTargetVelocity, AngularVelocity outtakeTargetVelocity) {
    intakeMotor.setVelocity(intakeTargetVelocity);
    outtakeMotor.setVelocity(outtakeTargetVelocity);
  }

  @Override
  public void setIntakeVoltage(Voltage volts) {
    intakeMotor.setVoltage(volts);
  }

  @Override
  public void setOuttakeVoltage(Voltage volts) {
    outtakeMotor.setVoltage(volts);
  }

  @Override
  public void setIntakeTargetVelocity(AngularVelocity velocity) {
    this.intakeTargetVelocity = velocity;
  }

  @Override
  public void setOuttakeTargetVelocity(AngularVelocity velocity) {
    this.outtakeTargetVelocity = velocity;
  }

  // Real-robot gains (WPILib units, volts per RPM) don't map onto the simulated TalonFXs; the sim
  // keeps its own gains from EndEffectorConstants.
  @Override
  public void setIntakePIDF(double kP, double kD, double kV) {}

  @Override
  public void setOuttakePIDF(double kP, double kD, double kV) {}

  @Override
  public void tuneIntake(double kP, double kD, double kV, AngularVelocity targetVelocity) {
    goToVelocity(targetVelocity, RPM.of(0));
  }

  @Override
  public void tuneOuttake(double kP, double kD, double kV, AngularVelocity targetVelocity) {
    goToVelocity(RPM.of(0), targetVelocity);
  }

  @Override
  public boolean intakeAtVelocity(AngularVelocity velocity) {
    return Math.abs(getIntakeVelocity().in(RPM) - velocity.in(RPM))
        <= EndEffectorConstants.kVelocityTolerance;
  }

  @Override
  public boolean outtakeAtVelocity(AngularVelocity velocity) {
    return Math.abs(getOuttakeVelocity().in(RPM) - velocity.in(RPM))
        <= EndEffectorConstants.kVelocityTolerance;
  }

  @Override
  public boolean intakeAtTargetVelocity() {
    return intakeAtVelocity(intakeTargetVelocity);
  }

  @Override
  public boolean outtakeAtTargetVelocity() {
    return outtakeAtVelocity(outtakeTargetVelocity);
  }

  @Override
  public boolean gamePieceDetected() {
    return gamePieceSensor.getAsBoolean();
  }

  @Override
  public AngularVelocity getIntakeVelocity() {
    return intakeRoller.getSpeed();
  }

  @Override
  public Voltage getIntakeVoltage() {
    return intakeMotor.getVoltage();
  }

  @Override
  public Current getIntakeCurrent() {
    return intakeMotor.getStatorCurrent();
  }

  @Override
  public AngularVelocity getIntakeTargetVelocity() {
    return intakeTargetVelocity;
  }

  @Override
  public Angle getIntakePosition() {
    return intakeMotor.getMechanismPosition();
  }

  @Override
  public AngularVelocity getOuttakeVelocity() {
    return outtakeRoller.getSpeed();
  }

  @Override
  public Voltage getOuttakeVoltage() {
    return outtakeMotor.getVoltage();
  }

  @Override
  public Current getOuttakeCurrent() {
    return outtakeMotor.getStatorCurrent();
  }

  @Override
  public AngularVelocity getOuttakeTargetVelocity() {
    return outtakeTargetVelocity;
  }

  @Override
  public Angle getOuttakePosition() {
    return outtakeMotor.getMechanismPosition();
  }

  @Override
  public double getDistance() {
    return getEndEffectorTofDistance().in(Millimeters);
  }

  @Override
  public Distance getEndEffectorTofDistance() {
    return gamePieceDetected() ? kSensorRangeWithCarrot : kSensorRangeEmpty;
  }

  @Override
  public void periodic() {
    intakeRoller.updateTelemetry();
    outtakeRoller.updateTelemetry();
    SmartDashboard.putBoolean("EndEffector Carrot detected", gamePieceDetected());
  }

  @Override
  public void simulationPeriodic() {
    intakeRoller.simIterate();
    outtakeRoller.simIterate();
  }
}
