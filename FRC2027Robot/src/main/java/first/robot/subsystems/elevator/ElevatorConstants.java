// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.elevator;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Value;
import static org.wpilib.units.Units.Volts;

import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Dimensionless;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;

/** Constants for the linear elevator attached to the arm. */
public final class ElevatorConstants {
  public static final int MOTOR_ID = 15;
  public static final Dimensionless GEAR_RATIO = Value.of(20.0);

  // Geometry
  public static final Distance DRUM_RADIUS = Meters.of(0.02);
  public static final Distance DRUM_CIRCUMFERENCE = DRUM_RADIUS.times(2.0 * Math.PI);
  public static final Mass CARRIAGE_MASS = Kilograms.of(5.0);
  public static final Distance MIN_HEIGHT = Meters.of(0.0);
  public static final Distance MAX_HEIGHT = Meters.of(0.5);
  public static final Distance START_HEIGHT = Meters.of(0.0);
  public static final Distance POSITION_TOLERANCE = Meters.of(0.01);
  public static final LinearVelocity VELOCITY_TOLERANCE = MetersPerSecond.of(0.02);
  public static final Time SETTLE_TIME = Seconds.of(0.2);

  // Preset heights
  public static final Distance STOWED_HEIGHT = Meters.of(0.0);
  public static final Distance INTAKE_HEIGHT = Meters.of(0.1);
  public static final Distance SCORE_HEIGHT = Meters.of(0.4);

  // Closed-loop gains (CTRE gains are raw coefficients)
  public static final double KP = 80.0;
  public static final double KD = 4.0;
  public static final double KS = 0.1;
  public static final double KV = 1.5;
  public static final double KA = 0.1;
  public static final Voltage GRAVITY_FEEDFORWARD = Volts.of(0.5);
  public static final Current STATOR_CURRENT_LIMIT = Amps.of(40.0);
  public static final Current SUPPLY_CURRENT_LIMIT = Amps.of(20.0);

  // Motion Magic limits
  public static final LinearVelocity CRUISE_VELOCITY = MetersPerSecond.of(0.4);
  public static final LinearAcceleration ACCELERATION = MetersPerSecondPerSecond.of(1.0);

  // Simulation gains and period
  public static final double SIM_KP = 20.0;
  public static final double SIM_KD = 2.0;
  public static final Time SIMULATION_PERIOD = Seconds.of(0.02);

  private ElevatorConstants() {}
}
