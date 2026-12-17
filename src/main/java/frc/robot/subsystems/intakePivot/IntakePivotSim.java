/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakePivot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import yams.mechanisms.config.ArmConfig;
import yams.mechanisms.positional.Arm;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;
import yams.motorcontrollers.remote.TalonFXWrapper;

/**
 * Simulated intake pivot built on a YAMS {@link Arm}, which models the motors, inertia, gravity and
 * hard stops and publishes a Mechanism2d for AdvantageScope.
 *
 * <p>Frames: the robot code treats positive pivot angle/voltage as "down" with 0 at the homing hard
 * stop. YAMS arms are positive "up" from horizontal, so this class negates angles, velocities and
 * voltages at its boundary. In the YAMS frame the homing hard stop is horizontal (0) and stowing
 * rotates the intake up toward {@code -kSimFarHardStop}.
 *
 * <p>The right motor is folded into the physics model ({@link IntakePivotConstants#kSimMotors} is
 * two motors), so only the left TalonFX is created.
 */
public class IntakePivotSim extends SubsystemBase implements IIntakePivot {

  private final SmartMotorController motor;
  private final Arm arm;

  private final Debouncer debouncer = new Debouncer(0.7, Debouncer.DebounceType.kBoth);
  private final Timer homingCurrentAndVelocityTimer = new Timer();

  private Angle targetAngle = Degrees.of(0);

  public IntakePivotSim() {
    SmartMotorControllerConfig motorConfig =
        new SmartMotorControllerConfig(this)
            .withControlMode(ControlMode.CLOSED_LOOP)
            .withClosedLoopController(IntakePivotConstants.kSimP, 0, IntakePivotConstants.kSimD)
            .withTrapezoidalProfile(
                IntakePivotConstants.kIntakePivotMaxVelocity,
                IntakePivotConstants.kIntakePivotMaxAcceleration)
            .withFeedforward(
                new ArmFeedforward(0, IntakePivotConstants.kSimG, IntakePivotConstants.kSimV))
            .withGearing(IntakePivotConstants.kIntakePivotGearRatio)
            .withMomentOfInertia(
                IntakePivotConstants.kSimArmLength, IntakePivotConstants.kSimArmMass)
            .withIdleMode(MotorMode.BRAKE)
            .withStatorCurrentLimit(IntakePivotConstants.kIntakePivotMaxCurrentStator)
            .withStartingPosition(IntakePivotConstants.kSimStartingAngle.unaryMinus())
            .withTelemetry("IntakePivotMotor", TelemetryVerbosity.HIGH);

    motor =
        new TalonFXWrapper(
            new TalonFX(IntakePivotConstants.kPivotLeftID),
            IntakePivotConstants.kSimMotors,
            motorConfig);

    arm =
        new Arm(
            new ArmConfig()
                .withLength(IntakePivotConstants.kSimArmLength)
                .withHardLimits(
                    IntakePivotConstants.kSimHomedHardStop.unaryMinus(),
                    IntakePivotConstants.kSimFarHardStop.unaryMinus())
                .withTelemetry("IntakePivot", TelemetryVerbosity.HIGH),
            motor);
  }

  @Override
  public void goToAngle(Angle targetAngle) {
    motor.setPosition(targetAngle.unaryMinus());
  }

  @Override
  public void setVoltage(Voltage targetVoltage) {
    motor.setVoltage(targetVoltage.unaryMinus());
  }

  @Override
  public void resetController() {
    // The TalonFX regenerates its Motion Magic profile from the current state on every new
    // setpoint.
  }

  @Override
  public void setTargetAngle(Angle targetAngle) {
    this.targetAngle = targetAngle;
  }

  @Override
  public void zeroEncoder() {
    motor.setEncoderPosition(IntakePivotConstants.kSimHomedHardStop.unaryMinus());
  }

  @Override
  public void resetHomingTimer() {
    homingCurrentAndVelocityTimer.stop();
    homingCurrentAndVelocityTimer.reset();
  }

  @Override
  public void setPIDF(double kP, double kD, double kG) {
    // Real-robot gains (WPILib units, volts per degree) don't map onto the simulated TalonFX; the
    // sim keeps its own gains from IntakePivotConstants.
  }

  @Override
  public void setContraints(AngularVelocity maxVelocity, AngularAcceleration maxAcceleration) {
    motor.setMotionProfileMaxVelocity(maxVelocity);
    motor.setMotionProfileMaxAcceleration(maxAcceleration);
  }

  @Override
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
  public boolean atTargetAngle(Angle targetAngle) {
    return Math.abs(getLeftAngle().in(Degrees) - targetAngle.in(Degrees))
        <= IntakePivotConstants.kPivotAngleTolerance.in(Degrees);
  }

  @Override
  public boolean atHomingCurrentAndVelocityThresholdForTime() {
    if (atHomingCurrentThreshold() && nearHomingVelocityThreshold()) {
      if (!homingCurrentAndVelocityTimer.isRunning()) {
        homingCurrentAndVelocityTimer.restart();
      }
      return homingCurrentAndVelocityTimer.hasElapsed(
          IntakePivotConstants.kIntakeHomingDebounceTime.in(Seconds));
    }
    resetHomingTimer();
    return false;
  }

  @Override
  public boolean atHomedPosition() {
    return debouncer.calculate(atHomingCurrentThreshold() && nearHomingVelocityThreshold());
  }

  /**
   * The real robot detects the hard stop from a current spike. The simulated current at a hard stop
   * isn't reliable, so here it means pushing into the homing hard stop.
   */
  @Override
  public boolean atHomingCurrentThreshold() {
    return getLeftAngle().in(Degrees)
            >= IntakePivotConstants.kSimHomedHardStop.in(Degrees)
                - IntakePivotConstants.kPivotAngleTolerance.in(Degrees)
        && motorVoltage().in(Volts) > 0;
  }

  @Override
  public boolean nearHomingVelocityThreshold() {
    return Math.abs(getLeftVelocity().in(DegreesPerSecond))
        <= IntakePivotConstants.kPivotHomingVelocityTolerance.in(DegreesPerSecond);
  }

  @Override
  public Time homingTimer() {
    return Seconds.of(homingCurrentAndVelocityTimer.get());
  }

  @Override
  public Angle getTargetAngle() {
    return targetAngle;
  }

  @Override
  public Angle getLeftAngle() {
    return arm.getAngle().unaryMinus();
  }

  @Override
  public Angle getRightAngle() {
    return getLeftAngle();
  }

  @Override
  public AngularVelocity getLeftVelocity() {
    return motor.getMechanismVelocity().unaryMinus();
  }

  @Override
  public AngularVelocity getRightVelocity() {
    return getLeftVelocity();
  }

  @Override
  public Voltage getLeftVoltage() {
    return motorVoltage();
  }

  @Override
  public Voltage getRightVoltage() {
    return motorVoltage();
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
  public Voltage inputVoltage() {
    return Volts.of(RobotController.getBatteryVoltage());
  }

  @Override
  public Voltage motorVoltage() {
    return motor.getVoltage().unaryMinus();
  }

  @Override
  public void periodic() {
    arm.updateTelemetry();
    SmartDashboard.putNumber("Intake Pivot Position", getLeftAngle().in(Degrees));
  }

  @Override
  public void simulationPeriodic() {
    arm.simIterate();
  }
}
