# Team 321 BunnyBots 2026: YAMS simulation test

A snapshot of FRC Team 321 (RoboLancers) robot code for BunnyBots 2026, taken December 14, 2026.
It is a proof of concept that uses [YAMS](https://yams.yassrobotics.com/) to simulate the robot's
mechanisms while the real robot runs separate WPILib and CTRE code.

This copy is for sharing and discussion. It is not the code the team competes with, and it won't
be kept up to date.

- Each subsystem has an interface (`IElevator`), real robot code (`ElevatorReal`) and a simulation
  (`ElevatorSim`). `RobotContainer` picks which one to use.
- To run it, open the folder in WPILib VS Code 2026 and choose **WPILib: Simulate Robot Code**.
- [SIMULATION.md](SIMULATION.md) has the details.

Written by the students and mentors of Team 321.
