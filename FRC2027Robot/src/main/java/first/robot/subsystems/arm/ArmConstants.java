// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.arm;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Value;
import static org.wpilib.units.Units.Volts;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Dimensionless;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;

/** Constants for the 2025-style single-jointed arm mechanism. */
public final class ArmConstants {
  public static final int MOTOR_ID = 13;
  public static final int FOLLOWER_MOTOR_ID = 14;
  public static final Dimensionless GEAR_RATIO = Value.of(100.0);

  // Arm geometry
  public static final Distance ARM_LENGTH = Meters.of(0.4);
  public static final MomentOfInertia ARM_MOI = KilogramSquareMeters.of(0.05);
  public static final Angle MIN_ANGLE = Degrees.of(-10.0);
  public static final Angle MAX_ANGLE = Degrees.of(100.0);
  public static final Angle START_ANGLE = Degrees.of(0.0);
  public static final Angle POSITION_TOLERANCE = Radians.of(0.05);
  public static final AngularVelocity VELOCITY_TOLERANCE = RotationsPerSecond.of(0.02);
  public static final Time SETTLE_TIME = Seconds.of(0.2);

  // Preset angles
  public static final Angle STOWED_ANGLE = Degrees.of(0.0);
  public static final Angle INTAKE_ANGLE = Degrees.of(-5.0);
  public static final Angle SCORE_ANGLE = Degrees.of(80.0);

  // Closed-loop gains (motor rotor rotations; CTRE gains are raw coefficients)
  public static final double KP = 60.0;
  public static final double KD = 2.0;
  public static final double KS = 0.1;
  public static final double KV = 1.8;
  public static final double KA = 0.1;
  public static final Voltage GRAVITY_FEEDFORWARD = Volts.of(0.8);
  public static final Current STATOR_CURRENT_LIMIT = Amps.of(40.0);
  public static final Current SUPPLY_CURRENT_LIMIT = Amps.of(20.0);

  // Motion Magic limits
  public static final AngularVelocity CRUISE_VELOCITY = RotationsPerSecond.of(1.5);
  public static final AngularAcceleration ACCELERATION = RotationsPerSecondPerSecond.of(3.0);

  // Simulation gains and period
  public static final double SIM_KP = 40.0;
  public static final double SIM_KD = 2.0;
  public static final Time SIMULATION_PERIOD = Seconds.of(0.02);

  private ArmConstants() {}
}
