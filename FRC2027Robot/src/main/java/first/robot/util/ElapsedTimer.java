// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.util;

import org.wpilib.units.measure.Time;

/** Measures elapsed time from a reset point. */
public final class ElapsedTimer {
  private final TimeSource clock;
  private Time start;

  public ElapsedTimer() {
    this(TimeSource.system());
  }

  public ElapsedTimer(TimeSource clock) {
    this.clock = clock;
    start = clock.now();
  }

  public void reset() {
    start = clock.now();
  }

  public boolean hasElapsed(Time duration) {
    return elapsed().gte(duration);
  }

  public Time elapsed() {
    return clock.now().minus(start);
  }
}
