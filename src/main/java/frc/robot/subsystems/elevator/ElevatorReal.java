/* (C) RoboLancers 2026 */
package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

@Logged
public class ElevatorReal extends SubsystemBase implements IElevator {

  TalonFX elevatorLeftMotor = new TalonFX(ElevatorConstants.kElevatorLeftMotorID);
  TalonFX elevatorRightMotor = new TalonFX(ElevatorConstants.kElevatorRightMotorID);

  private Distance zeroedHeight = ElevatorConstants.kStartingHeight;
  private Distance targetHeight = ElevatorConstants.kMaxHeight;

  private boolean hasHomed = false;

  public ElevatorReal() {
    configureMotors();
  }

  CurrentLimitsConfigs currentLimits =
      new CurrentLimitsConfigs()
          .withSupplyCurrentLimit(ElevatorConstants.kSupplyCurrentLimit)
          .withSupplyCurrentLimitEnable(ElevatorConstants.kSupplyLimitEnabled)
          .withStatorCurrentLimit(ElevatorConstants.kStatorCurrentLimit)
          .withStatorCurrentLimitEnable(ElevatorConstants.kStatorLimitEnabled);

  FeedbackConfigs feedback =
      new FeedbackConfigs().withSensorToMechanismRatio(ElevatorConstants.kElevatorGearRatio);

  MotorOutputConfigs motorOutputConfigLeft =
      new MotorOutputConfigs()
          .withNeutralMode(ElevatorConstants.kNeutralModeValue)
          .withInverted(ElevatorConstants.kLeftInversion);

  MotorOutputConfigs motorOutputConfigRight =
      new MotorOutputConfigs()
          .withNeutralMode(ElevatorConstants.kNeutralModeValue)
          .withInverted(ElevatorConstants.kRightInversion);

  TalonFXConfiguration motorConfigurationLeft =
      new TalonFXConfiguration()
          .withCurrentLimits(currentLimits)
          .withMotorOutput(motorOutputConfigLeft)
          .withFeedback(feedback);

  TalonFXConfiguration motorConfigurationRight =
      new TalonFXConfiguration()
          .withCurrentLimits(currentLimits)
          .withMotorOutput(motorOutputConfigRight)
          .withFeedback(feedback);

  private void configureMotors() {
    elevatorLeftMotor.getConfigurator().apply(motorConfigurationLeft);
    elevatorRightMotor.getConfigurator().apply(motorConfigurationRight);
  }

  public void updateHomedState() {
    hasHomed = true;
  }

  private double kP = 40;
  private double kI = 0;
  private double kD = 0;

  private double kS = 0;
  private double kG = 0.32;
  private double kV = 0;

  private Constraints elevatorConstraints =
      new Constraints(
          ElevatorConstants.kMaxVelocity.in(MetersPerSecond),
          ElevatorConstants.kMaxAcceleration.in(MetersPerSecondPerSecond));

  private ElevatorFeedforward elevatorFeedForward = new ElevatorFeedforward(kS, kG, kV);

  private ProfiledPIDController elevatorController =
      new ProfiledPIDController(kP, kI, kD, elevatorConstraints);

  public void goToHeight(Distance targetHeight) {
    // TODO: replace with best motor to get angle
    Distance currentHeight = getHeight();

    Voltage desiredPIDVoltage =
        Volts.of(elevatorController.calculate(currentHeight.in(Meters), targetHeight.in(Meters)));

    Voltage desiredFFVoltage = Volts.of(elevatorFeedForward.calculate(0));

    Voltage desiredVoltage = Volts.of(desiredPIDVoltage.in(Volts) + desiredFFVoltage.in(Volts));

    elevatorLeftMotor.setVoltage(desiredVoltage.in(Volts));
    elevatorRightMotor.setVoltage(desiredVoltage.in(Volts));
  }

  public void resetController() {
    elevatorController.reset(getHeight().in(Meters));
  }

  public void setTargetHeight(Distance height) {
    this.targetHeight = height;
  }

  @Logged(name = "elevatorLeftPitch")
  public Angle getLeftAngle() {
    Angle angle = elevatorLeftMotor.getPosition().getValue();
    return angle;
  }

  @Logged(name = "elevatorRightPitch")
  public Angle getRightAngle() {
    Angle angle = elevatorRightMotor.getPosition().getValue();
    return angle;
  }

  @Logged(name = "elevatorLeftVoltage")
  public Voltage getLeftVoltage() {
    Voltage voltage = elevatorLeftMotor.getMotorVoltage().getValue();
    return voltage;
  }

  @Logged(name = "elevatorRightVoltage")
  public Voltage getRightVoltage() {
    Voltage voltage = elevatorRightMotor.getMotorVoltage().getValue();
    return voltage;
  }

  @Logged(name = "elevatorLeftCurrent")
  public Current getLeftCurrent() {
    Current current = elevatorLeftMotor.getStatorCurrent().getValue();
    return current;
  }

  @Logged(name = "elevatorRightCurrent")
  public Current getRightCurrent() {
    Current current = elevatorRightMotor.getStatorCurrent().getValue();
    return current;
  }

  public boolean atHeight(Distance targetDistance) {
    boolean atTargetHeight =
        Math.abs(getHeight().in(Meters) - targetDistance.in(Meters))
            <= ElevatorConstants.kTargetDistanceTolerance.in(Meters);
    return atTargetHeight;
  }

  @Logged
  public boolean atHomedPosition() {
    LinearVelocity currentVelocity = getVelocity();
    Current currentAmps = getLeftCurrent();
    return Math.abs(currentVelocity.in(MetersPerSecond))
            < ElevatorConstants.kHomingVelocityThreshold.in(MetersPerSecond)
        && Math.abs(currentAmps.in(Amps)) > ElevatorConstants.kHomingCurrentThreshold.in(Amps);
  }

  @Logged
  public Distance getHeight() {
    return Meters.of(
        (getLeftAngle().in(Radians) * ElevatorConstants.kMotorPulleyRadius.in(Meters))
            + (ElevatorConstants.kMaxHeight.in(Meters)));
  }

  public void runVolts(Voltage volts) {
    elevatorLeftMotor.setVoltage(volts.in(Volts));
    elevatorRightMotor.setVoltage(volts.in(Volts));
  }

  public void zeroElevator() {
    elevatorLeftMotor.setPosition(ElevatorConstants.kDefaultAngle.in(Degrees));
    elevatorRightMotor.setPosition(ElevatorConstants.kDefaultAngle.in(Degrees));
  }

  @Logged(name = "velocity")
  public LinearVelocity getVelocity() {
    return MetersPerSecond.of(
        elevatorLeftMotor.getVelocity().getValue().in(RadiansPerSecond)
            * ElevatorConstants.kMotorPulleyRadius.in(Meters));
  }

  @Logged(name = "acceleration")
  public LinearAcceleration getAcceleration() {
    return MetersPerSecondPerSecond.of(
        elevatorLeftMotor.getAcceleration().getValue().in(RadiansPerSecondPerSecond)
            * ElevatorConstants.kMotorPulleyRadius.in(Meters));
  }

  public void setPIDF(double kP, double kD, double kG) {
    elevatorController.setP(kP);
    elevatorController.setD(kD);
    elevatorFeedForward.setKg(kG);
  }

  public void tune(double kP, double kD, double kG, Distance targetHeight) {
    setPIDF(kP, kD, kG);
    goToHeight(targetHeight);
  }

  public void updateZeroedHeight() {
    zeroedHeight = ElevatorConstants.kMaxHeight;
  }

  public boolean getHomedState() {
    return hasHomed;
  }

  @Logged(name = "InPivotCollisionZone")
  public boolean inPivotCollisionZone() {
    return getHeight().in(Meters) <= ElevatorConstants.kHoverHeight.in(Meters);
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Left Elevator Angle", getLeftAngle().in(Degrees));
    SmartDashboard.putNumber("Current Height", getHeight().in(Meters));
  }
}
