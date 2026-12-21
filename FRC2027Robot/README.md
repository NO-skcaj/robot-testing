# FRC 2027 Robot

Java robot project for the 2027 FIRST Robotics Competition season.

## Project details

- WPILib: `2027.1-1.0-beta`
- GradleRIO: `2027.1-1.0-beta`
- Java: 25
- Robot controller: Systemcore
- Framework: Command v3 (`OpModeRobot` + `Scheduler`)
- Template: Command v3 Robot Skeleton (Advanced)

The project contains the scheduler loop and telemetry update in
`src/main/java/first/robot/Robot.java`. It has no game-specific mechanisms yet.

## Before deploying

1. Set your team number in `.wpilib/wpilib_preferences.json`. It is currently the
   placeholder `9999`. You can also pass `-PteamNumber=YOUR_TEAM` to Gradle.
2. Install the Systemcore `2027.1.0-beta` image and FIRST Driver Station
   `2027.1.0-beta`. WPILib 2027 does not support the roboRIO.
3. Open this folder in the WPILib 2027 VS Code installation, not a system copy
   of VS Code.

## Common commands

Run these from the project folder:

```bash
./gradlew build
./gradlew test
./gradlew simulateJava
./gradlew deploy
```

`./gradlew build` compiles the robot and runs checks. `./gradlew deploy` sends
the robot program to the Systemcore for the team number in the preferences file.
