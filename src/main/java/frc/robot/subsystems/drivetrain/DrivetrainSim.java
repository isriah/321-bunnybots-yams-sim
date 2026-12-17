/* (C) RoboLancers 2026 */
package frc.robot.subsystems.drivetrain;

import static edu.wpi.first.units.Units.Seconds;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;

/**
 * Simulated drivetrain.
 *
 * <p>The swerve control code is identical to {@link DrivetrainReal}; Phoenix 6 ships a swerve
 * physics model ({@code SimSwerveDrivetrain}) that drives the simulated TalonFXs, CANcoders and
 * Pigeon 2 once {@link #updateSimState(double, double)} is called. This class just steps that model
 * on a fast notifier so odometry is smooth regardless of robot loop timing.
 */
public class DrivetrainSim extends DrivetrainReal {

  private final Notifier simNotifier;
  private double lastSimTime;

  public DrivetrainSim(
      SwerveDrivetrainConstants drivetrainConstants, SwerveModuleConstants<?, ?, ?>... modules) {
    super(drivetrainConstants, modules);

    lastSimTime = Utils.getCurrentTimeSeconds();
    simNotifier =
        new Notifier(
            () -> {
              double currentTime = Utils.getCurrentTimeSeconds();
              double deltaTime = currentTime - lastSimTime;
              lastSimTime = currentTime;
              updateSimState(deltaTime, RobotController.getBatteryVoltage());
            });
    simNotifier.setName("Drivetrain Sim");
    simNotifier.startPeriodic(DrivetrainConstants.kSimLoopPeriod.in(Seconds));
  }
}
