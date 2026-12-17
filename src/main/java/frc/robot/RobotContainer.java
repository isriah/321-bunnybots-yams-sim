/* (C) RoboLancers 2026 */
package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.HomeIntakeWithElevator;
import frc.robot.commands.ScoreOnQueuedLevel;
import frc.robot.sim.CarrotSim;
import frc.robot.subsystems.drivetrain.DrivetrainConstants;
import frc.robot.subsystems.drivetrain.DrivetrainReal;
import frc.robot.subsystems.drivetrain.DrivetrainSim;
import frc.robot.subsystems.drivetrain.IDrivetrain;
import frc.robot.subsystems.drivetrain.TunerConstants;
import frc.robot.subsystems.drivetrain.commands.AlignToPose;
import frc.robot.subsystems.drivetrain.commands.AlignToScoringPose;
import frc.robot.subsystems.drivetrain.commands.TeleopDrive;
import frc.robot.subsystems.drivetrain.commands.ZeroRobotHeading;
import frc.robot.subsystems.elevator.ElevatorConstants;
import frc.robot.subsystems.elevator.ElevatorReal;
import frc.robot.subsystems.elevator.ElevatorSim;
import frc.robot.subsystems.elevator.IElevator;
import frc.robot.subsystems.elevator.commands.ElevatorDefaultBehavior;
import frc.robot.subsystems.elevator.commands.ElevatorGoToBottomShelf;
import frc.robot.subsystems.elevator.commands.ElevatorGoToHeightPersist;
import frc.robot.subsystems.elevator.commands.ElevatorGoToHover;
import frc.robot.subsystems.elevator.commands.ElevatorGoToIndexHeight;
import frc.robot.subsystems.elevator.commands.ElevatorGoToMiddleShelf;
import frc.robot.subsystems.elevator.commands.ElevatorGoToOvenHeight;
import frc.robot.subsystems.elevator.commands.ElevatorGoToTopShelf;
import frc.robot.subsystems.elevator.commands.HomeElevator;
import frc.robot.subsystems.endEffector.EndEffectorConstants;
import frc.robot.subsystems.endEffector.EndEffectorReal;
import frc.robot.subsystems.endEffector.EndEffectorSim;
import frc.robot.subsystems.endEffector.IEndEffector;
import frc.robot.subsystems.endEffector.commands.EndEffectorGoToIndexVelocities;
import frc.robot.subsystems.endEffector.commands.EndEffectorGoToOuttakeVelocities;
import frc.robot.subsystems.endEffector.commands.EndEffectorGoToOvenScoringVelocities;
import frc.robot.subsystems.endEffector.commands.EndEffectorGoToReloadVelocities;
import frc.robot.subsystems.endEffector.commands.EndEffectorGoToReverseVelocities;
import frc.robot.subsystems.endEffector.commands.HaltEndEffector;
import frc.robot.subsystems.intakePivot.IIntakePivot;
import frc.robot.subsystems.intakePivot.IntakePivotCommands.IntakePivotDefaultBehavior;
import frc.robot.subsystems.intakePivot.IntakePivotCommands.IntakePivotGoToAnglePersist;
import frc.robot.subsystems.intakePivot.IntakePivotCommands.IntakePivotGoToDown;
import frc.robot.subsystems.intakePivot.IntakePivotCommands.IntakePivotGoToOven;
import frc.robot.subsystems.intakePivot.IntakePivotCommands.IntakePivotGoToStowed;
import frc.robot.subsystems.intakePivot.IntakePivotCommands.SetIntakePivotVoltage;
import frc.robot.subsystems.intakePivot.IntakePivotCommands.TuneIntakePivot;
import frc.robot.subsystems.intakePivot.IntakePivotConstants;
import frc.robot.subsystems.intakePivot.IntakePivotReal;
import frc.robot.subsystems.intakePivot.IntakePivotSim;
import frc.robot.subsystems.intakeRoller.IIntakeRollers;
import frc.robot.subsystems.intakeRoller.IntakeRollersReal;
import frc.robot.subsystems.intakeRoller.IntakeRollersSim;
import frc.robot.subsystems.intakeRoller.commands.HaltIntakeRollers;
import frc.robot.subsystems.intakeRoller.commands.IntakeRollersGoToIntakeVelocity;
import frc.robot.subsystems.intakeRoller.commands.IntakeRollersGoToOuttakeVelocity;
import frc.robot.subsystems.questNav.IQuestNav;
import frc.robot.subsystems.questNav.QuestNavReal;
import frc.robot.subsystems.questNav.QuestNavSim;
import frc.robot.util.ScoringPoses;
import java.util.function.Supplier;

@Logged
public class RobotContainer {

  public RobotContainer() {
    // configureTuningBindings();
    configureBindings();
    configureAutoCommands();
    configureAutoChooser();
  }

  private Distance queuedElevatorScoringHeight = ElevatorConstants.kShelveLevelOne;
  private String queuedScoringLevel = "Pantry Level 1";
  private Pose2d queuedScoringPose = ScoringPoses.getCenterPantryPose();

  private CommandXboxController driver = new CommandXboxController(0);
  private XboxController manipulator = new XboxController(1);

  private SendableChooser<Command> autoChooser;

  private XboxController getDriverController() {
    return driver.getHID();
  }

  // Stands in for the Time of Flight sensors in simulation; unused on the real robot.
  private final CarrotSim carrotSim = new CarrotSim();

  private final IDrivetrain drivetrain =
      RobotBase.isReal()
          ? new DrivetrainReal(
              TunerConstants.kTunerDrivetrain.getDriveTrainConstants(),
              TunerConstants.kTunerDrivetrain.getModuleConstants())
          : new DrivetrainSim(
              TunerConstants.kTunerDrivetrain.getDriveTrainConstants(),
              TunerConstants.kTunerDrivetrain.getModuleConstants());

  private final IIntakePivot intakePivot =
      RobotBase.isReal() ? new IntakePivotReal() : new IntakePivotSim();
  private final IEndEffector endEffector =
      RobotBase.isReal() ? new EndEffectorReal() : new EndEffectorSim(carrotSim::inEndEffector);
  private final IIntakeRollers intakeRollers =
      RobotBase.isReal() ? new IntakeRollersReal() : new IntakeRollersSim(carrotSim::inIntake);
  private final IElevator elevator = RobotBase.isReal() ? new ElevatorReal() : new ElevatorSim();
  private final IQuestNav questNav =
      RobotBase.isReal()
          ? new QuestNavReal()
          : new QuestNavSim(drivetrain::getPose, drivetrain::resetPose);

  private Trigger slowMode =
      driver.leftStick().or(driver.rightStick()).or(driver.rightTrigger()).or(driver.leftTrigger());
  private Trigger elevatorHasHomed = new Trigger(elevator::getHomedState);

  @Logged(name = "CurrentRobotPose")
  public Pose2d getRobotPose() {
    return questNav.getLatestQuestPose2d();
  }

  public double getLeftJoystickForward() {
    double magnitude =
        MathUtil.applyDeadband(
            Math.hypot(driver.getLeftY(), driver.getLeftX()), DrivetrainConstants.kDriveDeadband);
    double angleRadians =
        (driver.getLeftX() == 0) ? Math.PI / 2 : Math.atan(driver.getLeftY() / driver.getLeftX());
    return magnitude * Math.signum(driver.getLeftY()) * Math.abs(Math.sin(angleRadians));
  }

  public double getLeftJoystickStrafe() {
    double magnitude =
        MathUtil.applyDeadband(
            Math.hypot(driver.getLeftY(), driver.getLeftX()), DrivetrainConstants.kDriveDeadband);
    double angleRadians =
        (driver.getLeftX() == 0) ? Math.PI / 2 : Math.atan(driver.getLeftY() / driver.getLeftX());
    return magnitude * Math.signum(driver.getLeftX()) * Math.abs(Math.cos(angleRadians));
  }

  public double getRightJoystickStrafe() {
    double magnitude =
        MathUtil.applyDeadband(
            Math.hypot(driver.getRightY(), driver.getRightX()), DrivetrainConstants.kDriveDeadband);
    double angleRadians =
        (driver.getRightX() == 0)
            ? Math.PI / 2
            : Math.atan(driver.getRightY() / driver.getRightX());
    return -magnitude * Math.signum(driver.getRightX()) * Math.abs(Math.cos(angleRadians));
  }

  @Logged(name = "Forward Velocity")
  public double getForwardVelocity() {
    return (slowMode.getAsBoolean()
            ? DrivetrainConstants.kSlowModeMaxLinearVelocity.in(MetersPerSecond)
            : DrivetrainConstants.kMaxLinearVelocity.in(MetersPerSecond))
        * getLeftJoystickForward();
  }

  @Logged(name = "Strafe Velocity")
  public double getStrafeVelocity() {
    return (slowMode.getAsBoolean()
            ? DrivetrainConstants.kSlowModeMaxLinearVelocity.in(MetersPerSecond)
            : DrivetrainConstants.kMaxLinearVelocity.in(MetersPerSecond))
        * getLeftJoystickStrafe();
  }

  @Logged(name = "Turn Velocity")
  public double getTurnVelocity() {
    return (slowMode.getAsBoolean()
            ? DrivetrainConstants.kSlowModeMaxAngularVelocity.in(RadiansPerSecond)
            : DrivetrainConstants.kMaxAngularVelocity.in(RadiansPerSecond))
        * getRightJoystickStrafe();
  }

  private Command goToQueuedLevelCommand() {
    return new EndEffectorGoToIndexVelocities(endEffector)
        .alongWith(new ElevatorGoToHeightPersist(elevator, this::getQueuedElevatorScoringHeight));
  }

  private Command scoreOnQueuedLevelCommand() {
    return new ScoreOnQueuedLevel(elevator, endEffector, this::getQueuedElevatorScoringHeight)
        .withTimeout(EndEffectorConstants.kReloadCycle);
  }

  private Command scoreOnOvenWithIntakeCommand() {
    return new ElevatorGoToHover(elevator)
        .andThen(
            new ElevatorGoToHeightPersist(elevator, () -> ElevatorConstants.kHoverHeight)
                .alongWith(
                    new IntakePivotGoToOven(intakePivot, elevator)
                        .andThen(
                            new IntakePivotGoToAnglePersist(
                                    intakePivot, elevator, () -> IntakePivotConstants.kOvenSetpoint)
                                .alongWith(new IntakeRollersGoToOuttakeVelocity(intakeRollers)))));
  }

  private Command scoreOnOvenWithElevatorCommand() {
    return new ElevatorGoToOvenHeight(elevator)
        .andThen(
            new ElevatorGoToHeightPersist(elevator, () -> ElevatorConstants.kOvenLevel)
                .alongWith(new EndEffectorGoToOvenScoringVelocities(endEffector)));
  }

  private Command alignElevatorToShelfCommand() {
    return new AlignToScoringPose(
        this::getQueuedScoringPose, this::getRobotPose, drivetrain, questNav);
  }

  private Command alignElevatorToOvenCommand() {
    return new AlignToScoringPose(
        () -> ScoringPoses.getOvenPose(), this::getRobotPose, drivetrain, questNav);
  }

  private Command alignIntakeToOvenCommand() {
    return new AlignToPose(
        () -> ScoringPoses.getOvenPose(), this::getRobotPose, drivetrain, questNav);
  }

  private Command intakeCommand() {
    return new ElevatorGoToIndexHeight(elevator)
        .andThen(
            new ElevatorGoToHeightPersist(elevator, () -> ElevatorConstants.kIndexHeight)
                .alongWith(
                    new IntakeRollersGoToIntakeVelocity(intakeRollers)
                        .alongWith(
                            new EndEffectorGoToIndexVelocities(endEffector)
                                .alongWith(new IntakePivotGoToDown(intakePivot, elevator)))));
  }

  private void configureTuningBindings() {
    elevator.setDefaultCommand(
        new ElevatorGoToHeightPersist(elevator, () -> ElevatorConstants.kHoverHeight));
    intakePivot.setDefaultCommand(
        new SetIntakePivotVoltage(intakePivot, elevator, () -> Volts.of(0)));
    driver.b().whileTrue(new HomeElevator(elevator));
    driver.x().whileTrue(new TuneIntakePivot(intakePivot));
    driver.y().whileTrue(new HomeIntakeWithElevator(intakePivot, elevator));
  }

  private void configureBindings() {
    drivetrain.setDefaultCommand(
        new TeleopDrive(
            this::getForwardVelocity, this::getStrafeVelocity, this::getTurnVelocity, drivetrain));
    intakePivot.setDefaultCommand(new IntakePivotDefaultBehavior(intakePivot));
    intakeRollers.setDefaultCommand(new HaltIntakeRollers(intakeRollers));
    endEffector.setDefaultCommand(new HaltEndEffector(endEffector));
    elevator.setDefaultCommand(new ElevatorDefaultBehavior(elevator, intakePivot));

    driver.povUp().onTrue(new ZeroRobotHeading(drivetrain));

    // driver.povDown().whileTrue(new SetIntakePivotVoltage(intakePivot, ()-> Volts.of(-2)));

    driver.rightTrigger().and(elevatorHasHomed).whileTrue(goToQueuedLevelCommand());

    driver.rightTrigger().and(elevatorHasHomed).onFalse(scoreOnQueuedLevelCommand());

    driver.a().whileTrue(new HomeElevator(elevator));

    driver.povDown().whileTrue(new SetIntakePivotVoltage(intakePivot, elevator, () -> Volts.of(0)));

    driver
        .b()
        .and(elevatorHasHomed)
        .whileTrue(alignElevatorToShelfCommand().andThen(goToQueuedLevelCommand()));

    driver.b().and(elevatorHasHomed).onFalse(scoreOnQueuedLevelCommand());

    driver.leftTrigger().and(elevatorHasHomed).whileTrue(intakeCommand());

    driver.leftBumper().and(elevatorHasHomed).whileTrue(scoreOnOvenWithIntakeCommand());

    driver
        .x()
        .and(elevatorHasHomed)
        .whileTrue(alignIntakeToOvenCommand().andThen(scoreOnOvenWithIntakeCommand()));

    driver
        .y()
        .and(elevatorHasHomed)
        .whileTrue(alignElevatorToOvenCommand().andThen(scoreOnOvenWithElevatorCommand()));

    driver.rightBumper().and(elevatorHasHomed).whileTrue(scoreOnOvenWithElevatorCommand());

    driver
        .povLeft()
        .whileTrue(
            new IntakeRollersGoToOuttakeVelocity(intakeRollers)
                .alongWith(new EndEffectorGoToReverseVelocities(endEffector)));

    driver.povRight().whileTrue(new EndEffectorGoToOuttakeVelocities(endEffector));

    new Trigger(() -> manipulator.getPOV() == 270)
        .onTrue(
            Commands.runOnce(
                () -> {
                  queuedElevatorScoringHeight = ElevatorConstants.kShelveLevelOne;
                  queuedScoringLevel = "Pantry Level 1";
                }));
    new Trigger(() -> manipulator.getPOV() == 180)
        .onTrue(
            Commands.runOnce(
                () -> {
                  queuedElevatorScoringHeight = ElevatorConstants.kShelveLevelTwo;
                  queuedScoringLevel = "Pantry Level 2";
                }));
    new Trigger(() -> manipulator.getPOV() == 90)
        .onTrue(
            Commands.runOnce(
                () -> {
                  queuedElevatorScoringHeight = ElevatorConstants.kShelveLevelThree;
                  queuedScoringLevel = "Pantry Level 3";
                }));
    new Trigger(() -> manipulator.getPOV() == 0)
        .onTrue(
            Commands.runOnce(
                () -> {
                  queuedScoringPose = ScoringPoses.getFarLeftPantryPose();
                }));
    manipTrigger(2)
        .onTrue(
            Commands.runOnce(
                () -> {
                  queuedScoringPose = ScoringPoses.getLeftPantryPose();
                }));
    manipTrigger(3)
        .onTrue(
            Commands.runOnce(
                () -> {
                  queuedScoringPose = ScoringPoses.getCenterPantryPose();
                }));
    manipTrigger(8)
        .onTrue(
            Commands.runOnce(
                () -> {
                  queuedScoringPose = ScoringPoses.getRightPantryPose();
                }));
    manipTrigger(7)
        .onTrue(
            Commands.runOnce(
                () -> {
                  queuedScoringPose = ScoringPoses.getFarRightPantryPose();
                }));
  }

  @Logged(name = "QueuedElevatorScoringHeight")
  public Distance getQueuedElevatorScoringHeight() {
    return queuedElevatorScoringHeight;
  }

  @Logged(name = "QueuedScoringLevel")
  public String getQueuedScoringLevel() {
    return queuedScoringLevel;
  }

  @Logged(name = "QueuedScoringPose")
  public Pose2d getQueuedScoringPose() {
    return queuedScoringPose;
  }

  private Trigger manipTrigger(int button) {
    return new Trigger(() -> manipulator.getRawButton(button));
  }

  public Command scoreOnQueuedLevelWithTimeout(Supplier<Distance> heightSupplier) {
    return new ScoreOnQueuedLevel(elevator, endEffector, heightSupplier).withTimeout(1);
  }

  public void configureAutoCommands() {
    ElevatorGoToBottomShelf elevatorGoToBottomShelf = new ElevatorGoToBottomShelf(elevator);
    ElevatorGoToMiddleShelf elevatorGoToMiddleShelf = new ElevatorGoToMiddleShelf(elevator);
    ElevatorGoToTopShelf elevatorGoToTopShelf = new ElevatorGoToTopShelf(elevator);
    ElevatorGoToOvenHeight elevatorGoToOvenHeight = new ElevatorGoToOvenHeight(elevator);
    ElevatorGoToIndexHeight elevatorGoToIndexHeight = new ElevatorGoToIndexHeight(elevator);

    EndEffectorGoToOuttakeVelocities endEffectorGoToOuttakeVelocities =
        new EndEffectorGoToOuttakeVelocities(endEffector);
    EndEffectorGoToReloadVelocities endEffectorGoToReloadVelocities =
        new EndEffectorGoToReloadVelocities(endEffector);

    IntakePivotGoToDown intakePivotGoToDown = new IntakePivotGoToDown(intakePivot, elevator);
    IntakePivotGoToStowed intakePivotGoToStowed = new IntakePivotGoToStowed(intakePivot, elevator);

    IntakeRollersGoToIntakeVelocity intakeRollersGoToIntakeVelocity =
        new IntakeRollersGoToIntakeVelocity(intakeRollers);
    IntakeRollersGoToOuttakeVelocity intakeRollersGoToOuttakeVelocity =
        new IntakeRollersGoToOuttakeVelocity(intakeRollers);

    NamedCommands.registerCommand(
        "ElevatorGoToBottomShelf",
        scoreOnQueuedLevelWithTimeout(() -> ElevatorConstants.kShelveLevelOne));
    NamedCommands.registerCommand(
        "ElevatorGoToMiddleShelf",
        scoreOnQueuedLevelWithTimeout(() -> ElevatorConstants.kShelveLevelTwo));
    NamedCommands.registerCommand(
        "ElevatorGoToTopShelf",
        scoreOnQueuedLevelWithTimeout(() -> ElevatorConstants.kShelveLevelThree));
    NamedCommands.registerCommand(
        "ElevatorGoToOvenHeight",
        scoreOnQueuedLevelWithTimeout(() -> ElevatorConstants.kShelveLevelOne));
    NamedCommands.registerCommand(
        "ElevatorGoToIndexHeight",
        scoreOnQueuedLevelWithTimeout(() -> ElevatorConstants.kShelveLevelOne));

    NamedCommands.registerCommand(
        "EndEffectorGoToOuttakeVelocities", endEffectorGoToOuttakeVelocities);
    NamedCommands.registerCommand(
        "EndEffectorGoToReloadVelocities", endEffectorGoToReloadVelocities);

    NamedCommands.registerCommand("IntakePivotGoToDown", intakePivotGoToDown);
    NamedCommands.registerCommand("IntakePivotGoToStowed", intakePivotGoToStowed);

    NamedCommands.registerCommand(
        "IntakeRollersGoToIntakeVelocity", intakeRollersGoToIntakeVelocity);
    NamedCommands.registerCommand("IntakeCommand", intakeCommand());
    NamedCommands.registerCommand(
        "IntakeRollersGoToOuttakeVelocity", intakeRollersGoToOuttakeVelocity);
  }

  private void configureAutoChooser() {
    autoChooser = AutoBuilder.buildAutoChooser();
    autoChooser.setDefaultOption("DoNothing", Commands.none());
    SmartDashboard.putData("Auto Chooser", autoChooser);
  }

  @Logged(name = "autonomousCommand")
  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  /** Called from {@link Robot#simulationPeriodic()}; advances the simulated game pieces. */
  public void simulationPeriodic() {
    carrotSim.update(
        intakeRollers.getVelocity(),
        endEffector.getIntakeVelocity(),
        endEffector.getOuttakeVelocity(),
        RobotConstants.kRobotLoopPeriod.in(Seconds));
  }

  public IIntakePivot getIntakePivot() {
    return intakePivot;
  }

  public IIntakeRollers getIntakeRollers() {
    return intakeRollers;
  }

  public IEndEffector getEndEffector() {
    return endEffector;
  }

  public IElevator getElevator() {
    return elevator;
  }

  public IDrivetrain getDrivetrain() {
    return drivetrain;
  }

  public IQuestNav getQuestNav() {
    return questNav;
  }
}
