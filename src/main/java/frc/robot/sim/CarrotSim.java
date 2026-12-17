/* (C) RoboLancers 2026 */
package frc.robot.sim;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/**
 * Tiny game piece model for simulation. The Time of Flight sensors don't simulate, so this stands
 * in for them based on what the rollers are doing:
 *
 * <ol>
 *   <li>Spinning the intake rollers inward picks up a carrot (intake sensor sees it).
 *   <li>Indexing the end effector moves it from the intake into the end effector.
 *   <li>Spinning the end effector outtake (or reversing its intake motor) ejects it.
 *   <li>Reversing the intake rollers while the carrot is in the intake ejects it.
 * </ol>
 *
 * <p>Each step needs the rollers above {@link #kSpinningThreshold} for {@link #kTransferTime}
 * seconds. Toggle {@code Sim/Carrot In Intake} or {@code Sim/Carrot In End Effector} on
 * NetworkTables to place or remove a carrot by hand.
 */
@Logged
public class CarrotSim {

  private static final AngularVelocity kSpinningThreshold = RPM.of(100);
  private static final double kTransferTime = 0.25;

  private static final String kIntakeKey = "Sim/Carrot In Intake";
  private static final String kEndEffectorKey = "Sim/Carrot In End Effector";

  private boolean inIntake = false;
  private boolean inEndEffector = false;
  private double transferTimer = 0;

  public CarrotSim() {
    SmartDashboard.putBoolean(kIntakeKey, inIntake);
    SmartDashboard.putBoolean(kEndEffectorKey, inEndEffector);
  }

  public void update(
      AngularVelocity intakeRollerVelocity,
      AngularVelocity endEffectorIntakeVelocity,
      AngularVelocity endEffectorOuttakeVelocity,
      double dtSeconds) {
    // Pick up manual overrides from NetworkTables.
    inIntake = SmartDashboard.getBoolean(kIntakeKey, inIntake);
    inEndEffector = SmartDashboard.getBoolean(kEndEffectorKey, inEndEffector);

    double threshold = kSpinningThreshold.in(RPM);
    double roller = intakeRollerVelocity.in(RPM);
    double indexer = endEffectorIntakeVelocity.in(RPM);
    double shooter = endEffectorOuttakeVelocity.in(RPM);

    boolean transferring;
    if (inEndEffector) {
      transferring = shooter > threshold || indexer < -threshold;
    } else if (inIntake) {
      transferring = indexer > threshold || roller < -threshold;
    } else {
      transferring = roller > threshold;
    }

    transferTimer = transferring ? transferTimer + dtSeconds : 0;
    if (transferTimer >= kTransferTime) {
      transferTimer = 0;
      if (inEndEffector) {
        inEndEffector = false; // scored / ejected
      } else if (inIntake) {
        inIntake = false;
        inEndEffector = indexer > threshold; // indexed up, otherwise spat back out
      } else {
        inIntake = true; // picked up
      }
    }

    SmartDashboard.putBoolean(kIntakeKey, inIntake);
    SmartDashboard.putBoolean(kEndEffectorKey, inEndEffector);
  }

  public boolean inIntake() {
    return inIntake;
  }

  public boolean inEndEffector() {
    return inEndEffector;
  }
}
