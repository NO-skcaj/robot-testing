// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import first.robot.autonomous.BLinePathFollower;
import first.robot.subsystems.Superstructure;
import first.robot.subsystems.arm.ArmSubsystem;
import first.robot.subsystems.elevator.ElevatorSubsystem;
import first.robot.subsystems.intake.IntakeSubsystem;
import first.robot.subsystems.swerve.SwerveSubsystem;
import first.robot.subsystems.vision.Vision;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.button.CommandXboxController;

/** Creates the robot mechanisms and shared objects. */
public class RobotContainer {
  private final SwerveSubsystem swerve = new SwerveSubsystem();
  private final ArmSubsystem arm = new ArmSubsystem();
  private final ElevatorSubsystem elevator = new ElevatorSubsystem();
  private final IntakeSubsystem intake = new IntakeSubsystem();
  private final Superstructure superstructure = new Superstructure(arm, elevator);
  private final Vision vision = new Vision(swerve);
  private final BLinePathFollower pathFollower = new BLinePathFollower(swerve);
  private final CommandXboxController driver = new CommandXboxController(0);

  public RobotContainer() {
    applySafeDefaults();
  }

  /** Sets default commands that stop the swerve and intake and hold the arm and elevator. */
  public void applySafeDefaults() {
    swerve.setDefaultCommand(swerve.stopCommand());
    arm.setDefaultCommand(arm.holdCurrentPositionCommand());
    elevator.setDefaultCommand(elevator.holdCurrentHeightCommand());
    intake.setDefaultCommand(intake.stopCommand());
  }

  /** Forces all mechanisms to a safe state and restores safe default commands. */
  public void stopAll() {
    swerve.stopNow();
    arm.holdCurrentPosition();
    elevator.holdCurrentHeight();
    intake.stop();
    applySafeDefaults();
  }

  /** Reads sensors and logs inputs. Call before commands run. */
  public void updateInputs() {
    swerve.periodic();
    vision.periodic();
    arm.updateInputs();
    elevator.updateInputs();
    intake.updateInputs();

    Logger.recordOutput("Health/Swerve", swerve.isHealthy());
    Logger.recordOutput("Health/Arm", arm.isHealthy());
    Logger.recordOutput("Health/Elevator", elevator.isHealthy());
    Logger.recordOutput("Health/Intake", intake.isHealthy());
    Logger.recordOutput("Health/Vision", vision.isHealthy());
  }

  /** Writes mechanism outputs to hardware. Call after commands run. */
  public void applyOutputs() {
    arm.applyOutputs();
    elevator.applyOutputs();
    intake.applyOutputs();
  }

  public void simulationPeriodic() {
    swerve.simulationPeriodic();
    arm.simulationPeriodic();
    elevator.simulationPeriodic();
    intake.simulationPeriodic();
  }

  public void close() {
    swerve.close();
  }

  public SwerveSubsystem getSwerve() {
    return swerve;
  }

  public ArmSubsystem getArm() {
    return arm;
  }

  public ElevatorSubsystem getElevator() {
    return elevator;
  }

  public IntakeSubsystem getIntake() {
    return intake;
  }

  public Superstructure getSuperstructure() {
    return superstructure;
  }

  public Vision getVision() {
    return vision;
  }

  public BLinePathFollower getPathFollower() {
    return pathFollower;
  }

  public CommandXboxController getDriver() {
    return driver;
  }
}
