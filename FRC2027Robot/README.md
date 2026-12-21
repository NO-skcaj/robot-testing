# FRC 2027 Robot

Java robot project for the 2027 FIRST Robotics Competition season. Team 3824.

## Project details

- WPILib: `2027.1-1.0-beta`
- GradleRIO: `2027.1-1.0-beta`
- Java: 25
- Robot controller: Systemcore
- Framework: Command v3 (`Mechanism`, `Scheduler`)
- Logging: AdvantageKit (`LoggedOpModeRobot`, IO layers, AutoLog inputs, replay)
- Vendor libraries: CTRE Phoenix 6 (`26.70.0-alpha-2`), AdvantageKit (`27.0.0-alpha-7`), PhotonLib, LimelightLib 2, BLine-Lib 2027 (`2027.0.0-beta.3`)

## Code layout

- `src/main/java/first/robot/Robot.java` sets up AdvantageKit logging/replay and runs the
  Command v3 scheduler each loop.
- `src/main/java/first/robot/RobotContainer.java` creates the mechanisms, vision, safe defaults, and the shared `Superstructure` controller.
- `opmodes/` contains the auto-registered opmodes:
  - `TeleopOpMode` controls swerve with the controller and the arm, elevator, and intake with Commands v3 `StateMachine`s.
  - `AutonomousOpMode` follows the JSON BLine path `sample-straight`, moves the arm and elevator to score, runs the outtake, then stops.
  - `ProgrammaticPathAutoOpMode` follows the Java-built BLine path `curveAndTurn`, then scores in the same way.
  - `UtilityOpMode` tests the arm/elevator presets and outtake using a `StateMachine`.
- `autonomous/` contains the BLine integration:
  - `BLinePathFollower` sets global motion limits and builds `FollowPath` commands from the swerve pose and velocity callbacks.
  - `AutoPaths` holds sample paths built in Java code.
- `src/main/deploy/autos/` holds BLine runtime files:
  - `config.json` holds the default motion constraints and handoff mode.
  - `paths/sample-straight.json` and `paths/sample-curve.json` are sample JSON paths.
- `subsystems/swerve/` contains the CTRE swerve mechanism:
  - `TunerConstants.java` has the generated-style CTRE swerve constants.
  - `SwerveIO`, `SwerveIOReal`, `SwerveIOSim` separate hardware from the subsystem.
  - `SwerveSubsystem.java` logs inputs and outputs with AdvantageKit.
- `subsystems/arm/` contains the two-motor single-jointed arm:
  - `ArmIO`, `ArmIOReal` (leader TalonFX + follower TalonFX + Motion Magic), `ArmIOSim` (WPILib arm simulation).
  - `ArmSubsystem.java` logs inputs and a Mechanism2d view.
- `subsystems/elevator/` contains the linear elevator attached to the arm:
  - `ElevatorIO`, `ElevatorIOReal` (TalonFX + Motion Magic), `ElevatorIOSim` (WPILib `ElevatorSim`).
  - `ElevatorSubsystem.java` logs inputs and a Mechanism2d view.
- `subsystems/intake/` contains the intake-outtake roller:
  - `IntakeIO`, `IntakeIOReal` (TalonFX voltage control), `IntakeIOSim` (simple roller simulation).
  - `IntakeSubsystem.java` logs inputs and provides intake, outtake, and stop commands.
- `subsystems/vision/` contains AprilTag localization:
  - `PoseCameraIO` defines the camera IO interface and `VisionData`.
  - `PoseCameraIOPhoton`, `PoseCameraIOLimelight`, `PoseCameraIOSim`, and `PoseCameraIOReplay` hold all camera hardware calls.
  - `Vision` runs every configured camera, logs inputs with AdvantageKit, and sends pose estimates to the swerve pose estimator.
  - To add or remove a camera, edit only the `VisionConstants.CAMERAS` list.

## Safety and diagnostics

- IO inputs include connection and configuration status. Unhealthy mechanisms do not receive new targets.
- Arm and elevator holds latch one target. `isSettled()` checks position, speed, and a short stable time.
- `Superstructure` stages preset moves: retract the elevator, move the arm, then raise the elevator.
- Opmode start, end, and close use `stopAll()`. Timed auto and Utility steps have timeouts.
- Vision rejects bad timestamps, non-finite values, bad standard deviations, bad tags, and large pose jumps.
- BLine paths load with a guard. A missing or invalid path leaves auto in a safe stopped state.
- Health, vision reject counts, and the active superstructure phase are logged with AdvantageKit.
- Arm and elevator positions are still relative to the motor boot position. Add an absolute encoder or a homing routine before depending on presets on the real robot.

## Teleop controls

- Left stick / right stick: drive.
- A: stow arm and elevator.
- B: move arm and elevator to the intake preset.
- X: move arm and elevator to the score preset.
- Left trigger: run the intake roller.
- Right trigger: run the outtake roller.

## BLine path planning

BLine follows paths with the swerve pose and measured velocity. Path files load from
`deploy/autos/paths/` with `new Path("name")`. Java paths use the classes in
`bline.path.Path` and `AutoPaths.java`. Tune the motion limits in `BLinePathFollower.java`
and the PID gains there for the real robot.

Add JSON paths to `src/main/deploy/autos/paths/` and load them with
`pathFollower.followJsonPath("path-name")`. Add code paths as methods in `AutoPaths.java`
and follow them with `pathFollower.followPath(path)`.

## Simulation

Simulation support uses the mode in `Constants.simMode` (`SIM` or `REPLAY`):

- SIM runs the arm physics model (`SingleJointedArmSim`) and CTRE swerve simulation
  (`SwerveDrivetrain.updateSimState`).
- REPLAY reads a `.wpilog` file. Disable the simulation GUI and Driver Station before replay.
- Change `Constants.simMode` to `REPLAY` to replay the newest log.

## Before deploying

1. Team number is set to `3824` in `.wpilib/wpilib_preferences.json`.
2. Update the CAN IDs, encoder offsets, and gains in `TunerConstants.java`,
   `ArmConstants.java` (leader ID 13, follower ID 14), `ElevatorConstants.java` (ID 15),
   and `IntakeConstants.java` (ID 16) for the real robot. Change the follower alignment in
   `ArmIOReal.java` to `Aligned` if both arm motors turn the same direction. Edit the camera
   list in `VisionConstants.java` to add, remove, or change cameras. Tune BLine limits and
   PID gains in `BLinePathFollower.java`, and check `src/main/deploy/autos/config.json`.
3. Install the Systemcore `2027.1.0-beta` image and FIRST Driver Station
   `2027.1.0-beta`. WPILib 2027 does not support the roboRIO.
4. Arm and elevator encoders need an absolute sensor or homing step. Presets are not valid until the mechanism position is known.
5. Open this folder in the WPILib 2027 VS Code installation, not a system copy
   of VS Code.

## Common commands

Run these from the project folder:

```bash
./gradlew build
./gradlew test
./gradlew simulateJava
./gradlew replayWatch
./gradlew deploy
```

`./gradlew build` compiles the robot and runs checks. `./gradlew deploy` sends
the robot program to the Systemcore for the team number in the preferences file.
