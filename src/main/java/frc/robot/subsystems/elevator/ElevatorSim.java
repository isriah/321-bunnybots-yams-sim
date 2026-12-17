/* (C) RoboLancers 2026 */
package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import yams.mechanisms.config.ElevatorConfig;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;
import yams.motorcontrollers.remote.TalonFXWrapper;

/**
 * Simulated elevator built on YAMS. Physics (gravity, hard stops, motor model) comes from the YAMS
 * {@link yams.mechanisms.positional.Elevator}, which also publishes a Mechanism2d for
 * AdvantageScope.
 *
 * <p>The right motor is folded into the physics model ({@link ElevatorConstants#kSimMotors} is two
 * motors), so only the left TalonFX is created.
 */
public class ElevatorSim extends SubsystemBase implements IElevator {

  private final SmartMotorController motor;
  private final yams.mechanisms.positional.Elevator elevator;

  private Distance targetHeight = ElevatorConstants.kMaxHeight;
  private boolean hasHomed = false;

  public ElevatorSim() {
    SmartMotorControllerConfig motorConfig =
        new SmartMotorControllerConfig(this)
            .withControlMode(ControlMode.CLOSED_LOOP)
            .withClosedLoopController(ElevatorConstants.kSimP, 0, ElevatorConstants.kSimD)
            .withTrapezoidalProfile(
                ElevatorConstants.kMaxVelocity, ElevatorConstants.kMaxAcceleration)
            .withFeedforward(
                new ElevatorFeedforward(0, ElevatorConstants.kSimG, ElevatorConstants.kSimV))
            .withGearing(ElevatorConstants.kElevatorGearRatio)
            .withDrumRadius(ElevatorConstants.kMotorPulleyRadius)
            .withIdleMode(MotorMode.BRAKE)
            .withStatorCurrentLimit(ElevatorConstants.kStatorCurrentLimit)
            .withStartingPosition(ElevatorConstants.kStartingHeight)
            .withTelemetry("ElevatorMotor", TelemetryVerbosity.HIGH);

    motor =
        new TalonFXWrapper(
            new TalonFX(ElevatorConstants.kElevatorLeftMotorID),
            ElevatorConstants.kSimMotors,
            motorConfig);

    elevator =
        new yams.mechanisms.positional.Elevator(
            new ElevatorConfig()
                .withCarriageWeight(ElevatorConstants.kSimCarriageMass)
                .withHardLimits(ElevatorConstants.kSimMinHeight, ElevatorConstants.kMaxHeight)
                .withTelemetry("Elevator", TelemetryVerbosity.HIGH),
            motor);
  }

  @Override
  public void goToHeight(Distance targetHeight) {
    motor.setPosition(targetHeight);
  }

  @Override
  public void runVolts(Voltage volts) {
    motor.setVoltage(volts);
  }

  @Override
  public void resetController() {
    // The TalonFX regenerates its Motion Magic profile from the current state on every new
    // setpoint.
  }

  @Override
  public void setTargetHeight(Distance height) {
    this.targetHeight = height;
  }

  @Override
  public void setPIDF(double kP, double kD, double kG) {
    // Real-robot gains (WPILib units, volts per meter) don't map onto the simulated TalonFX; the
    // sim keeps its own gains from ElevatorConstants.
  }

  @Override
  public void tune(double kP, double kD, double kG, Distance targetHeight) {
    setPIDF(kP, kD, kG);
    goToHeight(targetHeight);
  }

  @Override
  public void zeroElevator() {
    // ElevatorReal zeroes the encoder at the top hard stop, where height reads kMaxHeight.
    motor.setEncoderPosition(ElevatorConstants.kMaxHeight);
  }

  @Override
  public void updateZeroedHeight() {}

  @Override
  public void updateHomedState() {
    hasHomed = true;
  }

  @Override
  public boolean getHomedState() {
    return hasHomed;
  }

  @Override
  public boolean atHeight(Distance targetDistance) {
    return Math.abs(getHeight().in(Meters) - targetDistance.in(Meters))
        <= ElevatorConstants.kTargetDistanceTolerance.in(Meters);
  }

  /**
   * The real robot detects the top hard stop from a current spike while stalled. The simulated
   * current at a hard stop isn't reliable, so here "homed" means stalled at the top hard stop.
   */
  @Override
  public boolean atHomedPosition() {
    return atHeight(ElevatorConstants.kMaxHeight)
        && Math.abs(getVelocity().in(MetersPerSecond))
            < ElevatorConstants.kHomingVelocityThreshold.in(MetersPerSecond);
  }

  @Override
  public boolean inPivotCollisionZone() {
    return getHeight().in(Meters) <= ElevatorConstants.kHoverHeight.in(Meters);
  }

  @Override
  public Distance getHeight() {
    return elevator.getHeight();
  }

  @Override
  public LinearVelocity getVelocity() {
    return elevator.getVelocity();
  }

  @Override
  public LinearAcceleration getAcceleration() {
    return motor.getMeasurementAcceleration();
  }

  /** Drum angle, zero at the top hard stop, matching what ElevatorReal reads from its encoder. */
  @Override
  public Angle getLeftAngle() {
    return Radians.of(
        (getHeight().in(Meters) - ElevatorConstants.kMaxHeight.in(Meters))
            / ElevatorConstants.kMotorPulleyRadius.in(Meters));
  }

  @Override
  public Angle getRightAngle() {
    return getLeftAngle();
  }

  @Override
  public Voltage getLeftVoltage() {
    return motor.getVoltage();
  }

  @Override
  public Voltage getRightVoltage() {
    return motor.getVoltage();
  }

  @Override
  public Current getLeftCurrent() {
    return motor.getStatorCurrent();
  }

  @Override
  public Current getRightCurrent() {
    return motor.getStatorCurrent();
  }

  @Override
  public void periodic() {
    elevator.updateTelemetry();
    SmartDashboard.putNumber("Current Height", getHeight().in(Meters));
  }

  @Override
  public void simulationPeriodic() {
    elevator.simIterate();
  }
}
