// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.swerve;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Time;

/** Hardware abstraction for the CTRE swerve drivetrain. */
public interface SwerveIO {
  default void updateInputs(SwerveIOInputs inputs) {}

  default void setFieldCentricVelocity(
      LinearVelocity vx, LinearVelocity vy, AngularVelocity omega) {}

  default void setRobotRelativeVelocity(
      LinearVelocity vx, LinearVelocity vy, AngularVelocity omega) {}

  default void seedFieldCentric() {}

  default void resetPose(Pose2d pose) {}

  default void addVisionMeasurement(
      Pose2d pose,
      Time timestamp,
      Distance xStdDev,
      Distance yStdDev,
      Angle headingStdDev) {}

  default void simulationPeriodic() {}

  default void close() {}
}
