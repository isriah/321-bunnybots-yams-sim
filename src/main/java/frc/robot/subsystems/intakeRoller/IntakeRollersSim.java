/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakeRoller;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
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
 * Simulated intake rollers built on a YAMS {@link FlyWheel}. The Time of Flight sensor is replaced
 * by {@code gamePieceSensor} (see {@link frc.robot.sim.CarrotSim}).
 */
public class IntakeRollersSim extends SubsystemBase implements IIntakeRollers {

  private static final Distance kSensorRangeWithCarrot = Inches.of(1);
  private static final Distance kSensorRangeEmpty = Inches.of(12);

  private final SmartMotorController motor;
  private final FlyWheel rollers;
  private final BooleanSupplier gamePieceSensor;

  private AngularVelocity targetVelocity = RPM.of(0);

  public IntakeRollersSim(BooleanSupplier gamePieceSensor) {
    this.gamePieceSensor = gamePieceSensor;

    SmartMotorControllerConfig motorConfig =
        new SmartMotorControllerConfig(this)
            .withControlMode(ControlMode.CLOSED_LOOP)
            .withClosedLoopController(IntakeRollersConstants.kSimP, 0, 0)
            .withFeedforward(new SimpleMotorFeedforward(0, IntakeRollersConstants.kSimV))
            .withGearing(IntakeRollersConstants.kGearRatio)
            .withMomentOfInertia(IntakeRollersConstants.kSimRollerMOI)
            .withIdleMode(
                IntakeRollersConstants.kNeutralMode == NeutralModeValue.Brake
                    ? MotorMode.BRAKE
                    : MotorMode.COAST)
            .withStatorCurrentLimit(IntakeRollersConstants.kStatorCurrentLimit)
            .withTelemetry("IntakeRollersMotor", TelemetryVerbosity.HIGH);

    motor =
        new TalonFXWrapper(
            new TalonFX(IntakeRollersConstants.kIRMotorID),
            IntakeRollersConstants.kSimMotor,
            motorConfig);

    rollers =
        new FlyWheel(
            new FlyWheelConfig()
                .withDiameter(IntakeRollersConstants.kSimRollerDiameter)
                .withTelemetry("IntakeRollers", TelemetryVerbosity.HIGH),
            motor);
  }

  @Override
  public void goToVelocity(AngularVelocity velocity) {
    motor.setVelocity(velocity);
  }

  @Override
  public void setVoltage(Voltage volts) {
    motor.setVoltage(volts);
  }

  @Override
  public void setTargetVelocity(AngularVelocity velocity) {
    this.targetVelocity = velocity;
  }

  @Override
  public void setPIDF(double kP, double kD, double kV) {
    // Real-robot gains (WPILib units, volts per RPM) don't map onto the simulated TalonFX; the sim
    // keeps its own gains from IntakeRollersConstants.
  }

  @Override
  public void tune(double kP, double kD, double kV, AngularVelocity targetVelocity) {
    goToVelocity(targetVelocity);
  }

  @Override
  public void counterReset() {}

  @Override
  public boolean atTarget() {
    return Math.abs(getVelocity().in(RPM) - targetVelocity.in(RPM))
        <= IntakeRollersConstants.kVelocityTolerance.in(RPM);
  }

  @Override
  public boolean gamePieceDetected() {
    return gamePieceSensor.getAsBoolean();
  }

  @Override
  public AngularVelocity getVelocity() {
    return rollers.getSpeed();
  }

  @Override
  public Voltage getVoltage() {
    return motor.getVoltage();
  }

  @Override
  public Current getCurrent() {
    return motor.getStatorCurrent();
  }

  @Override
  public Distance getIntakeTofDistanceInches() {
    return gamePieceDetected() ? kSensorRangeWithCarrot : kSensorRangeEmpty;
  }

  @Override
  public void periodic() {
    rollers.updateTelemetry();
    SmartDashboard.putNumber("getVoltage", getVoltage().in(Volts));
    SmartDashboard.putNumber("getVelocity", getVelocity().in(RPM));
  }

  @Override
  public void simulationPeriodic() {
    rollers.simIterate();
  }
}
