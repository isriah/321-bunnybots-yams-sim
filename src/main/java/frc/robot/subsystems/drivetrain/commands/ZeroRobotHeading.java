/* (C) RoboLancers 2026 */
package frc.robot.subsystems.drivetrain.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drivetrain.IDrivetrain;

public class ZeroRobotHeading extends Command {

  IDrivetrain drivetrain;

  public ZeroRobotHeading(IDrivetrain drivetrain) {
    this.drivetrain = drivetrain;
    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {}

  @Override
  public boolean isFinished() {
    return true;
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.getPigeon2().setYaw(0);
  }
}
