// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems;

/** Pure planner for staged arm/elevator preset moves. */
public final class SuperstructurePlanner {
  public enum Preset {
    HOLD,
    STOW,
    INTAKE,
    SCORE
  }

  public enum Phase {
    IDLE,
    RETRACT,
    ARM,
    ELEVATE,
    SETTLED
  }

  private Preset requested = Preset.HOLD;
  private Phase phase = Phase.IDLE;

  public Preset requested() {
    return requested;
  }

  public Phase phase() {
    return phase;
  }

  public void request(Preset preset) {
    if (preset == null) {
      return;
    }
    if (preset == Preset.HOLD) {
      hold();
      return;
    }
    if (preset != requested) {
      requested = preset;
      phase = Phase.RETRACT;
    }
  }

  public void hold() {
    requested = Preset.HOLD;
    phase = Phase.IDLE;
  }

  /**
   * Advances the staged move. The elevator must be retracted before the arm moves, then the
   * elevator raises after the arm reaches its target.
   */
  public void advance(boolean elevatorAtTravel, boolean armAtTarget, boolean bothAtTarget) {
    if (requested == Preset.HOLD) {
      phase = Phase.IDLE;
      return;
    }
    switch (phase) {
      case RETRACT -> {
        if (elevatorAtTravel) {
          phase = Phase.ARM;
        }
      }
      case ARM -> {
        if (armAtTarget) {
          phase = Phase.ELEVATE;
        }
      }
      case ELEVATE -> {
        if (bothAtTarget) {
          phase = Phase.SETTLED;
        }
      }
      default -> {}
    }
  }

  public boolean isAtRequestedPreset() {
    return requested != Preset.HOLD && phase == Phase.SETTLED;
  }
}
