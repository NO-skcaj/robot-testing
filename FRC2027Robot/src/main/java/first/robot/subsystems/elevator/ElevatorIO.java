// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.elevator;

import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Voltage;

/** Hardware abstraction for the elevator mechanism. */
public interface ElevatorIO {
  default void updateInputs(ElevatorIOInputs inputs) {}

  default void setTargetHeight(Distance height, Voltage feedforward) {}

  default void simulationPeriodic() {}
}
