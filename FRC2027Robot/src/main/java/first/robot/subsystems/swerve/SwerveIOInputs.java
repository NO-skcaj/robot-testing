// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.swerve;

import static org.wpilib.units.Units.Hertz;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Frequency;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Time;

/** AdvantageKit auto-logged inputs for the swerve drivetrain. */
@AutoLog
public class SwerveIOInputs {
  public Distance poseX = Meters.zero();
  public Distance poseY = Meters.zero();
  public Angle poseRotation = Radians.zero();

  public LinearVelocity velocityVx = MetersPerSecond.zero();
  public LinearVelocity velocityVy = MetersPerSecond.zero();
  public AngularVelocity velocityOmega = RadiansPerSecond.zero();

  public LinearVelocity frontLeftModuleSpeed = MetersPerSecond.zero();
  public Angle frontLeftModuleAngle = Radians.zero();
  public LinearVelocity frontRightModuleSpeed = MetersPerSecond.zero();
  public Angle frontRightModuleAngle = Radians.zero();
  public LinearVelocity backLeftModuleSpeed = MetersPerSecond.zero();
  public Angle backLeftModuleAngle = Radians.zero();
  public LinearVelocity backRightModuleSpeed = MetersPerSecond.zero();
  public Angle backRightModuleAngle = Radians.zero();

  public Frequency odometryFrequency = Hertz.zero();
  public Time timestamp = Seconds.zero();
}
