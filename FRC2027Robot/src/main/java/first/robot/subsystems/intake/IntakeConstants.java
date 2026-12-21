// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.intake;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Value;
import static org.wpilib.units.Units.Volts;

import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Dimensionless;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;

/** Constants for the intake-outtake roller mechanism. */
public final class IntakeConstants {
  public static final int MOTOR_ID = 16;
  public static final Dimensionless GEAR_RATIO = Value.of(10.0);

  public static final Voltage INTAKE_VOLTAGE = Volts.of(6.0);
  public static final Voltage OUTTAKE_VOLTAGE = Volts.of(-6.0);
  public static final Current STATOR_CURRENT_LIMIT = Amps.of(40.0);
  public static final Current SUPPLY_CURRENT_LIMIT = Amps.of(20.0);
  public static final Voltage MAX_VOLTAGE = Volts.of(12.0);

  public static final Time SIMULATION_PERIOD = Seconds.of(0.02);
  public static final Time SIM_TIME_CONSTANT = Seconds.of(0.1);

  private IntakeConstants() {}
}
