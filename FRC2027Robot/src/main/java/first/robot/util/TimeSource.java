// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.util;

import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Time;

/** Supplies the current robot time so timing logic can be tested with a fake clock. */
@FunctionalInterface
public interface TimeSource {
  Time now();

  static TimeSource system() {
    return RobotController::getMeasureMonotonicTime;
  }
}
