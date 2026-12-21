// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.swerve;

import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Time;

/** Simulation implementation for the CTRE swerve drivetrain. */
public class SwerveIOSim extends SwerveIOReal {
  private static final Time LOOP_PERIOD = Seconds.of(0.02);

  @Override
  public void updateInputs(SwerveIOInputs inputs) {
    super.updateInputs(inputs);
  }

  @Override
  public void simulationPeriodic() {
    drivetrain.updateSimState(
        LOOP_PERIOD.in(Seconds), RobotController.getMeasureBatteryVoltage().in(Volts));
  }
}
