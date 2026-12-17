/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakeRoller;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Millimeters;
import static edu.wpi.first.units.Units.Milliseconds;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.playingwithfusion.TimeOfFlight;
import com.playingwithfusion.TimeOfFlight.RangingMode;
import com.playingwithfusion.TimeOfFlight.Status;
import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeRollersReal extends SubsystemBase implements IIntakeRollers {

  TalonFX intakeRollerMotor = new TalonFX(IntakeRollersConstants.kIRMotorID);
  private final TimeOfFlight intakeDistanceSensor =
      new TimeOfFlight(IntakeRollersConstants.kTofSensorID);
  private final CarrotCounter carrotCounter = new CarrotCounter();

  @Logged private AngularVelocity targetVelocity = RPM.of(0);

  private CurrentLimitsConfigs currentLimits =
      new CurrentLimitsConfigs()
          .withSupplyCurrentLimit(IntakeRollersConstants.kSupplyCurrentLimit)
          .withSupplyCurrentLimitEnable(IntakeRollersConstants.kSupplyLimitEnabled)
          .withStatorCurrentLimit(IntakeRollersConstants.kStatorCurrentLimit)
          .withStatorCurrentLimitEnable(IntakeRollersConstants.kStatorLimitEnabled);

  private MotorOutputConfigs motorOutputs =
      new MotorOutputConfigs()
          .withNeutralMode(IntakeRollersConstants.kNeutralMode)
          .withInverted(IntakeRollersConstants.kInvertedValue);

  private FeedbackConfigs feedback =
      new FeedbackConfigs().withSensorToMechanismRatio(IntakeRollersConstants.kGearRatio);

  private TalonFXConfiguration talonFXConfiguration =
      new TalonFXConfiguration()
          .withCurrentLimits(currentLimits)
          .withMotorOutput(motorOutputs)
          .withFeedback(feedback);

  public IntakeRollersReal() {
    intakeRollerMotor.getConfigurator().apply(talonFXConfiguration);

    // Set the ranging mode,this means it will check a distance of up to 1.3 meters
    // (rangingMode.Short) for a time of 24 milliseconds
    // These values should probably be changed with testing
    intakeDistanceSensor.setRangingMode(
        RangingMode.Short, IntakeRollersConstants.kRangingSampleTime.in(Milliseconds));
  }

  // feedforward & feedback
  public double kP = 0;
  public double kI = 0;
  public double kD = 0;

  public double kS = 0;
  public double kV = 0.0071;

  private PIDController intakeRollersPIDController = new PIDController(kP, kI, kD);

  private SimpleMotorFeedforward intakeRollersFeedforward = new SimpleMotorFeedforward(kS, kV);

  @Logged
  public boolean atTarget() {
    return Math.abs(getVelocity().in(RPM) - targetVelocity.in(RPM))
        <= IntakeRollersConstants.kVelocityTolerance.in(RPM);
  }

  public void setTargetVelocity(AngularVelocity velocity) {
    this.targetVelocity = velocity;
  }

  public void setVoltage(Voltage volts) {
    intakeRollerMotor.setVoltage(volts.in(Volts));
  }

  public void goToVelocity(AngularVelocity velocity) {
    double volts =
        intakeRollersPIDController.calculate(getVelocity().in(RPM), velocity.in(RPM))
            + intakeRollersFeedforward.calculateWithVelocities(
                getVelocity().in(RPM), velocity.in(RPM));
    intakeRollerMotor.setVoltage(volts);
  }

  public void counterReset() {
    carrotCounter.reset();
  }

  // logs & methods
  @Logged(name = "getVoltage")
  public Voltage getVoltage() {
    Voltage volts = intakeRollerMotor.getMotorVoltage().getValue();
    return volts;
  }

  @Logged(name = "getCurrent")
  public Current getCurrent() {
    Current amps = intakeRollerMotor.getStatorCurrent().getValue();
    return amps;
  }

  @Logged(name = "getVelocity")
  public AngularVelocity getVelocity() {
    return intakeRollerMotor.getVelocity().getValue();
  }

  public void setPIDF(double kP, double kD, double kV) {
    intakeRollersPIDController.setP(kP);
    intakeRollersPIDController.setD(kD);
    intakeRollersFeedforward.setKv(kV);
  }

  public void tune(double kP, double kD, double kV, AngularVelocity targetVelocity) {
    setPIDF(kP, kD, kV);
    goToVelocity(targetVelocity);
  }

  @Logged(name = "IntakeTofDistance")
  public Distance getIntakeTofDistanceInches() {
    Distance distanceInMm =
        Millimeters.of(intakeDistanceSensor.getRange()); // Get distance and take it in as MM
    Distance distanceInInches = Inches.of(distanceInMm.in(Inches)); // Convert to inches
    return distanceInInches;
  }

  @Logged(name = "IntakeGamePieceDetected")
  public boolean gamePieceDetected() {
    return intakeDistanceSensor.getStatus().equals(Status.Valid)
        && getIntakeTofDistanceInches().in(Inches)
            < IntakeRollersConstants.kMinDistanceForDetection.in(
                Inches); // Returns true of the measurement recorded makes sense and is less than
    // 4.25 away from the sensor (value derived from CAD)
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("getVoltage", getVoltage().in(Volts));
    SmartDashboard.putNumber("getVelocity", getVelocity().in(RPM));
  }
}
