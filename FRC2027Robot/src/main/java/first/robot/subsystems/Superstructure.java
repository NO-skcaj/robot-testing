// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems;

import first.robot.subsystems.SuperstructurePlanner.Phase;
import first.robot.subsystems.SuperstructurePlanner.Preset;
import first.robot.subsystems.arm.ArmConstants;
import first.robot.subsystems.arm.ArmSubsystem;
import first.robot.subsystems.elevator.ElevatorConstants;
import first.robot.subsystems.elevator.ElevatorSubsystem;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;

/**
 * Coordinates the arm and elevator so the elevator retracts before the arm moves and raises
 * only after the arm reaches its target. All opmodes use this class for safe preset moves.
 */
public class Superstructure implements Mechanism {
  private final ArmSubsystem arm;
  private final ElevatorSubsystem elevator;
  private final SuperstructurePlanner planner = new SuperstructurePlanner();

  public Superstructure(ArmSubsystem arm, ElevatorSubsystem elevator) {
    this.arm = arm;
    this.elevator = elevator;
  }

  public Preset getRequestedPreset() {
    return planner.requested();
  }

  public Phase getPhase() {
    return planner.phase();
  }

  public void request(Preset preset) {
    planner.request(preset);
  }

  public void hold() {
    planner.hold();
    arm.holdCurrentPosition();
    elevator.holdCurrentHeight();
  }

  /** Runs one control step. Call from a scheduled command. */
  public void periodic() {
    Preset preset = planner.requested();
    Logger.recordOutput("Superstructure/Preset", preset);
    Logger.recordOutput("Superstructure/Phase", planner.phase());

    if (preset == Preset.HOLD) {
      planner.advance(false, false, false);
      arm.holdCurrentPosition();
      elevator.holdCurrentHeight();
      return;
    }

    Angle targetAngle = targetAngle(preset);
    Distance targetHeight = targetHeight(preset);

    boolean elevatorAtTravel = elevator.isAtTarget(ElevatorConstants.STOWED_HEIGHT);
    boolean armAtTarget = arm.isAtTarget(targetAngle);
    boolean bothAtTarget = armAtTarget && elevator.isAtTarget(targetHeight);
    planner.advance(elevatorAtTravel, armAtTarget, bothAtTarget);

    switch (planner.phase()) {
      case RETRACT -> {
        arm.holdCurrentPosition();
        elevator.setTargetHeight(ElevatorConstants.STOWED_HEIGHT);
      }
      case ARM -> {
        arm.setTargetPosition(targetAngle);
        elevator.setTargetHeight(ElevatorConstants.STOWED_HEIGHT);
      }
      case ELEVATE, SETTLED, IDLE -> {
        arm.setTargetPosition(targetAngle);
        elevator.setTargetHeight(targetHeight);
      }
    }
  }

  /** True when the requested preset is reached and both mechanisms are settled. */
  public boolean isAtRequestedPreset() {
    Preset preset = planner.requested();
    if (!planner.isAtRequestedPreset() || preset == Preset.HOLD) {
      return false;
    }
    return arm.isSettledAt(targetAngle(preset))
        && elevator.isSettledAt(targetHeight(preset));
  }

  public Command teleopCommand(
      BooleanSupplier stowButton, BooleanSupplier intakeButton, BooleanSupplier scoreButton) {
    return runRepeatedly(
            () -> {
              if (stowButton.getAsBoolean()) {
                request(Preset.STOW);
              } else if (intakeButton.getAsBoolean()) {
                request(Preset.INTAKE);
              } else if (scoreButton.getAsBoolean()) {
                request(Preset.SCORE);
              } else if (planner.requested() != Preset.HOLD && isAtRequestedPreset()) {
                hold();
              }
              periodic();
            })
        .named("Superstructure Teleop");
  }

  public Command moveToCommand(Preset preset) {
    return runRepeatedly(
            () -> {
              request(preset);
              periodic();
            })
        .named("Superstructure " + preset);
  }

  public Command holdCommand() {
    return runRepeatedly(
            () -> {
              hold();
              periodic();
            })
        .named("Superstructure Hold");
  }

  private static Angle targetAngle(Preset preset) {
    return switch (preset) {
      case STOW -> ArmConstants.STOWED_ANGLE;
      case INTAKE -> ArmConstants.INTAKE_ANGLE;
      case SCORE -> ArmConstants.SCORE_ANGLE;
      case HOLD -> armHoldAngle();
    };
  }

  private static Angle armHoldAngle() {
    return ArmConstants.STOWED_ANGLE;
  }

  private static Distance targetHeight(Preset preset) {
    return switch (preset) {
      case STOW -> ElevatorConstants.STOWED_HEIGHT;
      case INTAKE -> ElevatorConstants.INTAKE_HEIGHT;
      case SCORE -> ElevatorConstants.SCORE_HEIGHT;
      case HOLD -> ElevatorConstants.STOWED_HEIGHT;
    };
  }
}
