// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.autonomous;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;

import bline.path.Path;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** Sample BLine paths built directly in Java code. */
public final class AutoPaths {
  public static final String JSON_STRAIGHT_PATH = "sample-straight";
  public static final String JSON_CURVE_PATH = "sample-curve";

  /** Straight 3 metre drive from (0, 0) to (3, 0). */
  public static Path straightForward() {
    return new Path(
        new Path.Waypoint(
            new Pose2d(Meters.of(0.0), Meters.of(0.0), new Rotation2d(Degrees.zero()))),
        new Path.Waypoint(
            new Pose2d(Meters.of(3.0), Meters.of(0.0), new Rotation2d(Degrees.zero()))));
  }

  /** Curved drive from (0, 0) to (2.5, 1.5) with a 90 degree turn. */
  public static Path curveAndTurn() {
    Path.PathConstraints constraints =
        new Path.PathConstraints()
            .setMaxVelocityMetersPerSec(MetersPerSecond.of(2.0).in(MetersPerSecond))
            .setMaxAccelerationMetersPerSec2(
                MetersPerSecondPerSecond.of(2.5).in(MetersPerSecondPerSecond))
            .setEndTranslationToleranceMeters(
                BLinePathFollower.END_TRANSLATION_TOLERANCE.in(Meters))
            .setEndRotationToleranceDeg(
                BLinePathFollower.END_ROTATION_TOLERANCE.in(Degrees));

    return new Path(
        constraints,
        new Path.Waypoint(
            new Pose2d(Meters.of(0.0), Meters.of(0.0), new Rotation2d(Degrees.zero()))),
        new Path.TranslationTarget(new Translation2d(Meters.of(1.2), Meters.of(0.8)))
            .withHandoffDistanceMeters(BLinePathFollower.HANDOFF_RADIUS.in(Meters)),
        new Path.RotationTarget(new Rotation2d(Degrees.of(90.0)), 1.0, true),
        new Path.Waypoint(
            new Pose2d(Meters.of(2.5), Meters.of(1.5), new Rotation2d(Degrees.of(90.0)))));
  }

  private AutoPaths() {}
}
