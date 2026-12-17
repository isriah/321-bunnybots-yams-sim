# Simulation

Every subsystem has three files:

| File | What it is |
| --- | --- |
| `I<Name>.java` | The interface commands use (e.g. `IElevator`). |
| `<Name>Real.java` | The real robot code (TalonFXs, Time of Flight sensors, QuestNav). |
| `<Name>Sim.java` | A physics simulation with the same interface. |

`RobotContainer` picks `Real` on the robot and `Sim` in simulation (`RobotBase.isReal()`).
Commands only ever see the interface, so they run unchanged in both.

| Subsystem | Sim |
| --- | --- |
| Elevator | [YAMS](https://yams.yassrobotics.com/) `Elevator`: gravity, hard stops at 0 m and `kMaxHeight` |
| Intake pivot | YAMS `Arm`: gravity, hard stops (travel is a placeholder, see below) |
| Intake rollers, end effector | YAMS `FlyWheel` per motor |
| Drivetrain | CTRE's built-in swerve sim (same code as the real drivetrain) |
| QuestNav | Reports the simulated drivetrain pose, always connected |
| Time of Flight sensors | `sim/CarrotSim`, a small game piece model (see below) |

## Running it

1. In VS Code: **WPILib: Simulate Robot Code** (or `./gradlew simulateJava`) and pick **Sim GUI**.
2. In the Sim GUI, drag a controller from *System Joysticks* onto *Joysticks* port 0 (driver)
   and port 1 (manipulator). Set the robot state to *Teleoperated* or *Autonomous*.
3. Open AdvantageScope and choose **File → Connect to Simulator**.

The elevator still has to home before most buttons work, exactly like the real robot. Entering
teleop or auto schedules `HomeElevator`, which drives up to the top hard stop.

## What to look at in AdvantageScope

- **Field (2D/3D):** `Robot/m_robotContainer/drivetrain/Measured Robot Pose`.
- **Swerve:** `Robot/m_robotContainer/drivetrain/Measured Module States` and `Target Module States`.
- **Mechanism:** `SmartDashboard/Elevator/mechanism`, `SmartDashboard/IntakePivot/mechanism`.
  YAMS draws the setpoint in white and the hard limits in green/red.
- **Line graphs:** `Robot/m_robotContainer/<subsystem>/...` uses the same keys as real robot
  logs, so you can save a layout once and use it for sim and match logs.
- **Motor details:** `Mechanisms/<Name>/<Motor>/...` (setpoints, voltage, current).
  Gains can be live-tuned under `Tuning/<Name>/...`.

## Game pieces in sim

There's no simulated Time of Flight sensor, so `CarrotSim` fakes them:

- Spinning the intake rollers inward picks up a carrot.
- Indexing the end effector moves it up into the end effector.
- Spinning the outtake (or reversing) ejects it.

Each step takes 0.25 s. You can also place or remove a carrot by toggling
`SmartDashboard/Sim/Carrot In Intake` or `Sim/Carrot In End Effector` from the Sim GUI's
NetworkTables view.

## Sim-only constants

Each `<Name>Constants.java` has a "Simulation only" block. Those values never touch the real
robot. Some of them are guesses (marked `TODO`): carriage and intake mass, intake length and
travel, and roller sizes. They're worth filling in from CAD.

YAMS runs closed loop on the simulated TalonFX, so the sim gains are in Phoenix units: volts per
mechanism rotation, not volts per meter or degree. That's why the real robot's tuning commands
don't change the sim gains.
