// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.arm;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

/** Hardware abstraction for the arm mechanism. */
public interface ArmIO {
  default void updateInputs(ArmIOInputs inputs) {}

  default void setTargetPosition(
      Angle position, AngularVelocity velocity, Voltage feedforward) {}

  default void simulationPeriodic() {}
}
