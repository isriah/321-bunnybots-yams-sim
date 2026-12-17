/* (C) RoboLancers 2026 */
package frc.robot.subsystems.intakeRoller;

public class CarrotCounter {

  private int carrotCount = 0;
  private boolean intakePreviouslyDetected = false;
  private boolean endEffectorPreviouslyDetected = false;

  public void update(boolean intakeCarrotDetected, boolean endEffectorCarrotDetected) {
    if (intakeCarrotDetected && !intakePreviouslyDetected) {
      carrotCount++; // Increase count when the carrot first touches the edge of intake tof sensor.
    }
    if (!endEffectorCarrotDetected && endEffectorPreviouslyDetected) {
      carrotCount--; // Decreases count when the the carrot exits the e]nd effector
    }

    intakePreviouslyDetected =
        intakeCarrotDetected; // Ensures the count does not go up multiple times per schedular cycle
    endEffectorPreviouslyDetected = endEffectorCarrotDetected;
  }

  public int getCount() {
    return carrotCount;
  }

  public void reset() {
    carrotCount = 0;
  }
}
