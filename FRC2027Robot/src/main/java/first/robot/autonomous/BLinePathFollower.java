// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.autonomous;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.DegreesPerSecondPerSecond;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;

import bline.commands.FollowPath;
import bline.following.DriveType;
import bline.path.Path;
import first.robot.subsystems.swerve.SwerveSubsystem;
import java.util.Optional;
import org.wpilib.command3.Command;
import org.wpilib.math.controller.PIDController;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;

/** Builds BLine path-following commands for the swerve drivetrain. */
public class BLinePathFollower {
  // Motion limits, converted to the raw units that BLine expects.
  public static final LinearVelocity MAX_VELOCITY = MetersPerSecond.of(3.0);
  public static final LinearAcceleration MAX_ACCELERATION = MetersPerSecondPerSecond.of(3.0);
  public static final AngularVelocity MAX_ROTATION_VELOCITY = DegreesPerSecond.of(360.0);
  public static final AngularAcceleration MAX_ROTATION_ACCELERATION =
      DegreesPerSecondPerSecond.of(720.0);
  public static final Distance END_TRANSLATION_TOLERANCE = Meters.of(0.03);
  public static final Angle END_ROTATION_TOLERANCE = Degrees.of(2.0);
  public static final Distance HANDOFF_RADIUS = Meters.of(0.3);

  private final FollowPath.Builder builder;

  public BLinePathFollower(SwerveSubsystem swerve) {
    Path.setDefaultGlobalConstraints(
        new Path.DefaultGlobalConstraints(
            MAX_VELOCITY.in(MetersPerSecond),
            MAX_ACCELERATION.in(MetersPerSecondPerSecond),
            MAX_ROTATION_VELOCITY.in(DegreesPerSecond),
            MAX_ROTATION_ACCELERATION.in(DegreesPerSecondPerSecond),
            END_TRANSLATION_TOLERANCE.in(Meters),
            END_ROTATION_TOLERANCE.in(Degrees),
            HANDOFF_RADIUS.in(Meters)));

    // Translation and cross-track errors use metres; heading error uses radians.
    PIDController translation = new PIDController(5.0, 0.0, 0.0);
    PIDController rotation = new PIDController(3.0, 0.0, 0.0);
    PIDController crossTrack = new PIDController(2.0, 0.0, 0.0);

    builder =
        new FollowPath.Builder(
                DriveType.SWERVE,
                swerve,
                swerve::getPose,
                swerve::resetPose,
                swerve::getMeasuredRobotRelativeVelocity,
                swerve::driveRobotRelative,
                translation,
                rotation,
                crossTrack)
            .withDefaultShouldFlip();
  }

  /** Builds a command that resets the pose to the path start, then follows the path. */
  public Command followPath(Path path) {
    return builder.build(path).withPoseReset();
  }

  /** Builds a command that follows the path from the current pose. */
  public Command followPathWithoutReset(Path path) {
    return builder.build(path);
  }

  /** Loads and checks a path JSON file without throwing. */
  public static Optional<Path> tryLoadJsonPath(String pathName) {
    if (pathName == null || pathName.isBlank()) {
      return Optional.empty();
    }
    try {
      Path path = new Path(pathName);
      if (!path.isValid()) {
        return Optional.empty();
      }
      return Optional.of(path);
    } catch (RuntimeException e) {
      return Optional.empty();
    }
  }

  /** Loads a path JSON file from deploy/autos/paths and checks it. */
  public Path loadJsonPath(String pathName) {
    return tryLoadJsonPath(pathName)
        .orElseThrow(() -> new IllegalStateException("Invalid BLine path: " + pathName));
  }

  /** Loads and follows a path JSON file from deploy/autos/paths. */
  public Command followJsonPath(String pathName) {
    return followPath(loadJsonPath(pathName));
  }

  /** Loads and follows a path JSON file, returning empty when the path is invalid. */
  public Optional<Command> tryFollowJsonPath(String pathName) {
    return tryLoadJsonPath(pathName).map(this::followPath);
  }
}
