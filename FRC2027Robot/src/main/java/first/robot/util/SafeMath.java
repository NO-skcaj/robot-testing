// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.util;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;

/** Small math helpers that reject invalid numbers and shape driver inputs. */
public final class SafeMath {
  public static final double CONTROLLER_DEADBAND = 0.08;

  private SafeMath() {}

  public static boolean isFinite(double value) {
    return Double.isFinite(value);
  }

  public static boolean isFinite(Angle value) {
    return value != null && Double.isFinite(value.in(Radians));
  }

  public static boolean isFinite(Distance value) {
    return value != null && Double.isFinite(value.in(Meters));
  }

  public static boolean isFinite(LinearVelocity value) {
    return value != null && Double.isFinite(value.in(MetersPerSecond));
  }

  public static boolean isFinite(AngularVelocity value) {
    return value != null && Double.isFinite(value.in(RadiansPerSecond));
  }

  public static boolean isFinite(Voltage value) {
    return value != null && Double.isFinite(value.in(Volts));
  }

  public static boolean isFinite(Time value) {
    return value != null && Double.isFinite(value.in(Seconds));
  }

  public static double clamp(double value, double min, double max) {
    if (!isFinite(value)) {
      return 0.0;
    }
    return Math.max(min, Math.min(max, value));
  }

  public static double clampFinite(double value, double min, double max, double fallback) {
    if (!isFinite(value)) {
      return fallback;
    }
    return Math.max(min, Math.min(max, value));
  }

  /** Clamps a joystick value to [-1, 1], removes small values, and rescales the rest. */
  public static double applyDeadband(double value, double deadband) {
    if (!isFinite(value)) {
      return 0.0;
    }
    double clamped = Math.max(-1.0, Math.min(1.0, value));
    double dead = Math.max(0.0, Math.min(0.95, deadband));
    if (Math.abs(clamped) <= dead) {
      return 0.0;
    }
    double scaled = (Math.abs(clamped) - dead) / (1.0 - dead);
    return Math.copySign(scaled, clamped);
  }

  public static double applyDeadband(double value) {
    return applyDeadband(value, CONTROLLER_DEADBAND);
  }
}
