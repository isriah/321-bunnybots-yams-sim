/* (C) RoboLancers 2026 */
package frc.robot.subsystems.endEffector;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Millimeters;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.playingwithfusion.TimeOfFlight;
import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

@Logged
public class EndEffectorReal extends SubsystemBase implements IEndEffector {

  public EndEffectorReal() {
    configureMotors();
  }

  TalonFX intakeMotor = new TalonFX(EndEffectorConstants.kIntakeMotorID);
  TalonFX outtakeMotor = new TalonFX(EndEffectorConstants.kOuttakeMotorID);

  TimeOfFlight endEffectorDistanceSensor = new TimeOfFlight(EndEffectorConstants.kDistanceSensorID);

  private AngularVelocity intakeTargetVelocity = RPM.of(0);
  private AngularVelocity outtakeTargetVelocity = RPM.of(0);

  // Configurations
  private CurrentLimitsConfigs currentLimits =
      new CurrentLimitsConfigs()
          .withSupplyCurrentLimit(EndEffectorConstants.kSupplyCurrentLimit)
          .withSupplyCurrentLimitEnable(EndEffectorConstants.kSupplyCurrentEnabled)
          .withStatorCurrentLimit(EndEffectorConstants.kStatorCurrentLimit)
          .withStatorCurrentLimitEnable(EndEffectorConstants.kStatorCurrentEnabled);

  private MotorOutputConfigs intakeMotorOutputConfiguration =
      new MotorOutputConfigs()
          .withInverted(EndEffectorConstants.kIntakeInversion)
          .withNeutralMode(EndEffectorConstants.kIntakeNeutralMode);

  private MotorOutputConfigs outtakeMotorOutputConfiguration =
      new MotorOutputConfigs()
          .withInverted(EndEffectorConstants.kOuttakeInversion)
          .withNeutralMode(EndEffectorConstants.kOuttakeNeutralMode);

  private FeedbackConfigs intakeFeedbackConfigs =
      new FeedbackConfigs()
          .withSensorToMechanismRatio(EndEffectorConstants.kEndEffectorIntakeMotorRatio);

  private FeedbackConfigs outtakeFeedbackConfigs =
      new FeedbackConfigs()
          .withSensorToMechanismRatio(EndEffectorConstants.kEndEffectorOuttakeMotorRatio);

  private TalonFXConfiguration intakeMotorConfiguration =
      new TalonFXConfiguration()
          .withCurrentLimits(currentLimits)
          .withMotorOutput(intakeMotorOutputConfiguration)
          .withFeedback(intakeFeedbackConfigs);

  private TalonFXConfiguration outtakeMotorConfiguration =
      new TalonFXConfiguration()
          .withCurrentLimits(currentLimits)
          .withMotorOutput(outtakeMotorOutputConfiguration)
          .withFeedback(outtakeFeedbackConfigs);

  public void configureMotors() {
    intakeMotor.getConfigurator().apply(intakeMotorConfiguration);
    outtakeMotor.getConfigurator().apply(outtakeMotorConfiguration);
  }

  // PID tuning
  private double kIntakeProportional = 0;
  private double kIntakeIntegral = 0;
  private double kIntakeDerivative = 0;

  private double kOuttakeProportional = 0;
  private double kOuttakeIntegral = 0;
  private double kOuttakeDerivative = 0;

  private PIDController intakeController =
      new PIDController(kIntakeProportional, kIntakeIntegral, kIntakeDerivative);

  private PIDController outtakeController =
      new PIDController(kOuttakeProportional, kOuttakeIntegral, kOuttakeDerivative);

  // FeedForward
  private double kIntakeStaticFriction = 0;
  private double kIntakeVelocity = 0.00655;
  private SimpleMotorFeedforward intakeFeedForward =
      new SimpleMotorFeedforward(kIntakeStaticFriction, kIntakeVelocity);

  private double kOuttakeStaticFriction = 0;
  private double kOuttakeVelocity = 0.0033;
  private SimpleMotorFeedforward outtakeFeedForward =
      new SimpleMotorFeedforward(kOuttakeStaticFriction, kOuttakeVelocity);

  // Tuning
  public void setIntakePIDF(double kP, double kD, double kV) {
    intakeController.setP(kP);
    intakeController.setD(kD);
    intakeFeedForward.setKv(kV);
  }

  public void setOuttakePIDF(double kP, double kD, double kV) {
    outtakeController.setP(kP);
    outtakeController.setD(kD);
    outtakeFeedForward.setKv(kV);
  }

  public void tuneIntake(double kP, double kD, double kV, AngularVelocity targetVelocity) {
    setIntakePIDF(kP, kD, kV);
    goToVelocity(targetVelocity, RPM.of(0));
  }

  public void tuneOuttake(double kP, double kD, double kV, AngularVelocity targetVelocity) {
    setOuttakePIDF(kP, kD, kV);
    goToVelocity(RPM.of(0), targetVelocity);
  }

  // Setters
  public void setIntakeTargetVelocity(AngularVelocity velocity) {
    this.intakeTargetVelocity = velocity;
  }

  public void setOuttakeTargetVelocity(AngularVelocity velocity) {
    this.outtakeTargetVelocity = velocity;
  }

  public void setIntakeVoltage(Voltage volts) {
    intakeMotor.setVoltage(volts.in(Volts));
  }

  public void setOuttakeVoltage(Voltage volts) {
    outtakeMotor.setVoltage(volts.in(Volts));
  }

  // Checks if the motor is at velocity
  public boolean intakeAtVelocity(AngularVelocity velocity) {
    return Math.abs(getIntakeVelocity().in(RPM) - velocity.in(RPM))
        <= EndEffectorConstants.kVelocityTolerance;
  }

  public boolean outtakeAtVelocity(AngularVelocity velocity) {
    return Math.abs(getOuttakeVelocity().in(RPM) - velocity.in(RPM))
        <= EndEffectorConstants.kVelocityTolerance;
  }

  // Calculates the velocity using PID and FeedForward
  public void goToVelocity(
      AngularVelocity intakeTargetVelocity, AngularVelocity outtakeTargetVelocity) {
    Voltage intakeCalculatedPIDVoltage =
        Volts.of(
            intakeController.calculate(getIntakeVelocity().in(RPM), intakeTargetVelocity.in(RPM)));
    Voltage intakeCalculatedFFVoltage =
        Volts.of(
            intakeFeedForward.calculateWithVelocities(
                getIntakeVelocity().in(RPM), intakeTargetVelocity.in(RPM)));
    Voltage intakeDesiredVoltage =
        Volts.of(intakeCalculatedPIDVoltage.in(Volts) + intakeCalculatedFFVoltage.in(Volts));

    Voltage outtakeCalculatedPIDVoltage =
        Volts.of(
            outtakeController.calculate(
                getOuttakeVelocity().in(RPM), outtakeTargetVelocity.in(RPM)));
    Voltage outtakeCalculatedFFVoltage =
        Volts.of(
            outtakeFeedForward.calculateWithVelocities(
                getOuttakeVelocity().in(RPM), outtakeTargetVelocity.in(RPM)));
    Voltage outtakeDesiredVoltage =
        Volts.of(outtakeCalculatedPIDVoltage.in(Volts) + outtakeCalculatedFFVoltage.in(Volts));

    intakeMotor.setVoltage(intakeDesiredVoltage.in(Volts));
    outtakeMotor.setVoltage(outtakeDesiredVoltage.in(Volts));
  }

  @Logged(name = "EndEffectorIntakeVelocity")
  public AngularVelocity getIntakeVelocity() {
    return intakeMotor.getVelocity().getValue();
  }

  @Logged(name = "EndEffectorIntakeVoltage")
  public Voltage getIntakeVoltage() {
    return intakeMotor.getMotorVoltage().getValue();
  }

  @Logged(name = "EndEffectorIntakeCurrent")
  public Current getIntakeCurrent() {
    return intakeMotor.getStatorCurrent().getValue();
  }

  @Logged(name = "EndEffectorIntakeTargetVelocity")
  public AngularVelocity getIntakeTargetVelocity() {
    return intakeTargetVelocity;
  }

  @Logged(name = "EndEffectorIntakeAtTargetVelocity")
  public boolean intakeAtTargetVelocity() {
    return Math.abs(intakeMotor.getVelocity().getValue().in(RPM) - intakeTargetVelocity.in(RPM))
        <= EndEffectorConstants.kVelocityTolerance;
  }

  @Logged(name = "EndEfectorIntakePosition")
  public Angle getIntakePosition() {
    return intakeMotor.getPosition().getValue();
  }

  @Logged(name = "EndEffectorOuttakeVelocity")
  public AngularVelocity getOuttakeVelocity() {
    return outtakeMotor.getVelocity().getValue();
  }

  @Logged(name = "EndEffectorOuttakeVoltage")
  public Voltage getOuttakeVoltage() {
    return outtakeMotor.getMotorVoltage().getValue();
  }

  @Logged(name = "EndEffectorOuttakeCurrent")
  public Current getOuttakeCurrent() {
    return outtakeMotor.getStatorCurrent().getValue();
  }

  @Logged(name = "EndEffectorOuttakeTargetVelocity")
  public AngularVelocity getOuttakeTargetVelocity() {
    return outtakeTargetVelocity;
  }

  @Logged(name = "EndEffectorOuttakeAtTargetVelocity")
  public boolean outtakeAtTargetVelocity() {
    return Math.abs(outtakeMotor.getVelocity().getValue().in(RPM) - outtakeTargetVelocity.in(RPM))
        <= EndEffectorConstants.kVelocityTolerance;
  }

  @Logged(name = "EndEfectorOuttakePosition")
  public Angle getOuttakePosition() {
    return outtakeMotor.getPosition().getValue();
  }

  @Logged(name = "endEffectorDistance")
  public double getDistance() {
    return endEffectorDistanceSensor.getRange();
  }

  @Logged(name = "endEffectorTofDistance")
  public Distance getEndEffectorTofDistance() {
    Distance distanceInMm =
        Millimeters.of(endEffectorDistanceSensor.getRange()); // Get distance and take it in as MM
    return distanceInMm;
  }

  @Logged(name = "endEffectorGamePieceDetected")
  public boolean gamePieceDetected() {
    return getEndEffectorTofDistance().in(Millimeters)
        < EndEffectorConstants.kDetectionRange.in(Millimeters);
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("EndEffector Intake Velocity", getIntakeVelocity().in(RPM));
    SmartDashboard.putNumber("EndEffector Intake Voltage", getIntakeVoltage().in(Volts));
    SmartDashboard.putNumber("EndEffector Outtake Velocity", getOuttakeVelocity().in(RPM));
    SmartDashboard.putNumber("EndEffector Outtake Voltage", getOuttakeVoltage().in(Volts));
    SmartDashboard.putNumber("EndEffector Intake Position", getIntakePosition().in(Degrees));
    SmartDashboard.putNumber("EndEffector Outtake Position", getOuttakePosition().in(Degrees));
    SmartDashboard.putBoolean("EndEffector Carrot detected", gamePieceDetected());
    SmartDashboard.putNumber(
        "EndEffector get Distance", (getEndEffectorTofDistance()).in(Millimeters));
  }
}
