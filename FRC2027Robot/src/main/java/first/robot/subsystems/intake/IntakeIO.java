// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.intake;

import org.wpilib.units.measure.Voltage;

/** Hardware abstraction for the intake-outtake roller mechanism. */
public interface IntakeIO {
  default void updateInputs(IntakeIOInputs inputs) {}

  default void setVoltage(Voltage voltage) {}

  default void simulationPeriodic() {}
}
