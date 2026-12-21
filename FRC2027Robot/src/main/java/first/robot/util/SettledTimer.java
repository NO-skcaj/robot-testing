// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.util;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.units.measure.Time;

/** Tracks whether a condition has stayed true for a minimum time. */
public final class SettledTimer {
  private final TimeSource clock;
  private Time stableSince = null;

  public SettledTimer() {
    this(TimeSource.system());
  }

  public SettledTimer(TimeSource clock) {
    this.clock = clock;
  }

  public boolean update(boolean condition, Time requiredDuration) {
    return update(condition, clock.now(), requiredDuration);
  }

  public boolean update(boolean condition, Time now, Time requiredDuration) {
    if (!condition || !SafeMath.isFinite(now) || !SafeMath.isFinite(requiredDuration)) {
      stableSince = null;
      return false;
    }
    if (stableSince == null) {
      stableSince = now;
    }
    if (requiredDuration.in(Seconds) <= 0.0) {
      return true;
    }
    return now.minus(stableSince).gte(requiredDuration);
  }

  public void reset() {
    stableSince = null;
  }
}
