/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakePivot;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.DegreesPerSecondPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakePivotReal extends SubsystemBase implements IIntakePivot {

  // Pid Values
  // TODO: Test/find correct values for these
  private double kP = 0;
  private double kI = 0;
  private double kD = 0;

  private double kS = 0;
  private double kG = 0;
  private double kV = 0;

  @Logged(name = "target voltage")
  public double targetVoltage = 0;

  // Target values, are set and received in the code
  private Angle targetAngle = Degrees.of(0);

  private final Timer homingCurrentAndVelocityTimer = new Timer();

  // Create Motors
  private final TalonFX leftMotor = new TalonFX(IntakePivotConstants.kPivotLeftID);

  private final TalonFX rightMotor = new TalonFX(IntakePivotConstants.kPivotRightID);

  private final Debouncer debouncer = new Debouncer(0.7, Debouncer.DebounceType.kBoth);

  // Set the current limits for the pivot motors
  private final CurrentLimitsConfigs currentLimits =
      new CurrentLimitsConfigs()
          .withSupplyCurrentLimit(IntakePivotConstants.kIntakePivotMaxCurrentSupply.in(Amps))
          .withSupplyCurrentLimitEnable(IntakePivotConstants.kIntakePivotCurrentLimitSupplyEnabled)
          .withStatorCurrentLimit(IntakePivotConstants.kIntakePivotMaxCurrentStator.in(Amps))
          .withStatorCurrentLimitEnable(IntakePivotConstants.kIntakePivotCurrentLimitStatorEnabled);

  // Set motor inversions and neutral modes
  private final MotorOutputConfigs leftMotorOutputs =
      new MotorOutputConfigs()
          .withNeutralMode(IntakePivotConstants.kNeutralMode)
          .withInverted(IntakePivotConstants.kLeftMotorInversion);

  private final MotorOutputConfigs rightMotorOutputs =
      new MotorOutputConfigs()
          .withNeutralMode(IntakePivotConstants.kNeutralMode)
          .withInverted(IntakePivotConstants.kRightMotorInversion);

  // Set feedback configs (Just the Gear ratio)
  private final FeedbackConfigs feedbackConfigs =
      new FeedbackConfigs().withSensorToMechanismRatio(IntakePivotConstants.kIntakePivotGearRatio);

  private final TalonFXConfiguration leftTalonFXConfiguration =
      new TalonFXConfiguration()
          .withCurrentLimits(currentLimits)
          .withMotorOutput(leftMotorOutputs)
          .withFeedback(feedbackConfigs);

  private final TalonFXConfiguration rightTalonFXConfiguration =
      new TalonFXConfiguration()
          .withCurrentLimits(currentLimits)
          .withMotorOutput(rightMotorOutputs)
          .withFeedback(feedbackConfigs);

  private Constraints PIDConstraints =
      new Constraints(
          IntakePivotConstants.kIntakePivotMaxVelocity.in(DegreesPerSecond),
          IntakePivotConstants.kIntakePivotMaxAcceleration.in(DegreesPerSecondPerSecond));
  private ProfiledPIDController pivotController =
      new ProfiledPIDController(kP, kI, kD, PIDConstraints);
  private ArmFeedforward pivotFeedforward = new ArmFeedforward(kS, kG, kV);

  // Constructor
  public IntakePivotReal() {
    configureMotors(); // Configure the motors
  }

  /* METHODS */

  public void resetController() {
    pivotController.reset(getLeftAngle().in(Degrees));
  }

  public void goToAngle(Angle targetAngle) {

    // Gets the value of the left angle
    Angle leftAngle = getLeftAngle();

    // Calculate the voltages for PID and feedForward
    Voltage calculatedPIDVoltage =
        Volts.of(pivotController.calculate(leftAngle.in(Degrees), targetAngle.in(Degrees)));
    Voltage calculatedFeedForwardVoltage =
        Volts.of(pivotFeedforward.calculate(targetAngle.in(Radians), 0));

    // Calculate the desired voltage
    Voltage desiredVoltage =
        Volts.of(calculatedFeedForwardVoltage.in(Volts) + calculatedPIDVoltage.in(Volts));

    // Set the voltage for both the left and right motors
    targetVoltage = desiredVoltage.in(Volts);
    leftMotor.setVoltage(desiredVoltage.in(Volts));
    rightMotor.setVoltage(desiredVoltage.in(Volts));
  }

  // Returns true if the motor is above the homing current for a specified time
  public boolean atHomingCurrentAndVelocityThresholdForTime() {
    // Start checking only when there is a current spike and low velocity (near zero degrees per
    // second and above 20 amps)
    if (atHomingCurrentThreshold() && nearHomingVelocityThreshold()) {

      // If the timer is not running (i.e the first schedular run after the method is called) start
      // the timer
      if (!homingCurrentAndVelocityTimer.isRunning()) {
        homingCurrentAndVelocityTimer.restart();
      }

      // Return true only when the timer has reached the homing current debounce time
      return homingCurrentAndVelocityTimer.hasElapsed(
          IntakePivotConstants.kIntakeHomingDebounceTime);

    } else {
      homingCurrentAndVelocityTimer
          .stop(); // Stop the timer when the homing conditions are not met (in the homing command,
      // the motor voltage is set to 0 after homing so the current should drop below
      // the threshold and this code should run.)
      homingCurrentAndVelocityTimer.reset(); // Reset the timer to zero
      return false; // Return false when the conditions are not met
    }
  }

  @Logged(name = "At Homed Position")
  public boolean atHomedPosition() {
    return debouncer.calculate(atHomingCurrentThreshold() && nearHomingVelocityThreshold());
  }

  @Logged(name = "supply voltage")
  public Voltage inputVoltage() {
    return leftMotor.getSupplyVoltage().getValue();
  }

  @Logged(name = "motor voltage")
  public Voltage motorVoltage() {
    return leftMotor.getMotorVoltage().getValue();
  }

  public void resetHomingTimer() {
    homingCurrentAndVelocityTimer.stop(); // Stop the timer
    homingCurrentAndVelocityTimer.reset(); // set the timer to zero
  }

  public void setVoltage(Voltage targetVoltage) {
    // Configure follower
    // Set the voltage for both the left and right motors
    this.targetVoltage = targetVoltage.in(Volts);

    leftMotor.setVoltage(targetVoltage.in(Volts));
    rightMotor.setVoltage(targetVoltage.in(Volts));
  }

  // Apply motor configurations listed above. Is run in the constructor
  private void configureMotors() {
    leftMotor.getConfigurator().apply(leftTalonFXConfiguration);
    rightMotor.getConfigurator().apply(rightTalonFXConfiguration);
  }

  /*
   * Setters and getters for target and voltages
   */
  public void setTargetAngle(Angle targetAngle) {
    this.targetAngle = targetAngle;
  }

  // Command to zero the encoders
  public void zeroEncoder() {
    leftMotor.setPosition(0);
    rightMotor.setPosition(0);
  }

  /*
   * Methods that check when target values are reached
   * Methods for target angles and voltages
   * both intake a target value and when that angle reaches a certain tolerance it returns true
   * used in commands for finishing.
   */
  public boolean atTargetAngle(Angle targetAngle) {
    boolean atTargetAngle =
        Math.abs(getLeftAngle().in(Degrees) - targetAngle.in(Degrees))
            <= IntakePivotConstants.kPivotAngleTolerance.in(Degrees);
    return atTargetAngle;
  }

  /*
   * The following are logging methods for the intake pivot
   * There are values for the left and right of each motor
   * These methods log angles, voltages, and current respectively
   * There is also one method that says if the left motor has passed the hard stop current limit, used in zero-ing.
   */

  @Logged(name = "LeftPivotAngle")
  public Angle getLeftAngle() {
    Angle angle = leftMotor.getPosition().getValue();
    return angle;
  }

  @Logged(name = "RightPivotAngle")
  public Angle getRightAngle() {
    Angle angle = rightMotor.getPosition().getValue();
    return angle;
  }

  @Logged(name = "LeftPivotVoltage")
  public Voltage getLeftVoltage() {
    return leftMotor.getMotorVoltage().getValue();
  }

  @Logged(name = "RightPivotVoltage")
  public Voltage getRightVoltage() {
    return rightMotor.getMotorVoltage().getValue();
  }

  @Logged(name = "LeftPivotCurrent")
  public Current getLeftCurrent() {
    return leftMotor.getStatorCurrent().getValue();
  }

  @Logged(name = "RightPivotCurrent")
  public Current getRightCurrent() {
    return rightMotor.getStatorCurrent().getValue();
  }

  @Logged(name = "LeftPivotVelocity")
  public AngularVelocity getLeftVelocity() {
    return leftMotor.getVelocity().getValue();
  }

  @Logged(name = "RightPivotVelocity")
  public AngularVelocity getRightVelocity() {
    return rightMotor.getVelocity().getValue();
  }

  @Logged(name = "AtHomingCurrentThreshold")
  public boolean atHomingCurrentThreshold() {
    return Math.abs(getLeftCurrent().in(Amps))
        >= IntakePivotConstants.kIntakeHomingCurrent.in(Amps);
  }

  @Logged(name = "nearHomingVelocityThreshold")
  public boolean nearHomingVelocityThreshold() {
    return Math.abs(getLeftVelocity().in(DegreesPerSecond))
        <= IntakePivotConstants.kPivotHomingVelocityTolerance.in(
            DegreesPerSecond); // There is no target value because the target value is zero and
    // x-0=x :)
  }

  @Logged(name = "homingTimer")
  public Time homingTimer() {
    return Seconds.of(homingCurrentAndVelocityTimer.get());
  }

  @Logged(name = "TargetAngle")
  public Angle getTargetAngle() {
    return targetAngle;
  }

  public void setPIDF(double kP, double kD, double kG) {
    pivotController.setP(kP);
    pivotController.setD(kD);
    pivotFeedforward.setKg(kG);
  }

  public void setContraints(AngularVelocity maxVelocity, AngularAcceleration maxAcceleration) {
    Constraints updatedConstraints =
        new Constraints(
            maxVelocity.in(DegreesPerSecond), maxAcceleration.in(DegreesPerSecondPerSecond));
    pivotController.setConstraints(updatedConstraints);
  }

  public void tune(
      double kP,
      double kD,
      double kG,
      AngularVelocity maxVelocity,
      AngularAcceleration maxAcceleration,
      Angle targetAngle) {
    setPIDF(kP, kD, kG);
    setContraints(maxVelocity, maxAcceleration);
    goToAngle(targetAngle);
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Intake Pivot Position", getLeftAngle().in(Degrees));
  }
}
