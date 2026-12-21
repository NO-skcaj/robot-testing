// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPIBL BSD license file in the root directory of this project.

package first.robot.subsystems.vision;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.units.measure.Time;

/** Rejects bad vision measurements before they reach the pose estimator. */
public final class VisionValidator {
  public enum RejectReason {
    NONE,
    NULL_DATA,
    NON_FINITE_POSE,
    NON_FINITE_TIMESTAMP,
    STALE_TIMESTAMP,
    FUTURE_TIMESTAMP,
    NON_FINITE_STD_DEV,
    BAD_STD_DEV,
    NO_TAGS,
    BAD_TAG_ID,
    POSE_JUMP
  }

  public record Result(boolean accepted, RejectReason reason) {
    public static Result accept() {
      return new Result(true, RejectReason.NONE);
    }

    public static Result reject(RejectReason reason) {
      return new Result(false, reason);
    }
  }

  private VisionValidator() {}

  public static Result validate(
      PoseCameraIO.VisionData data, Pose2d currentPose, Time now) {
    if (data == null || data.pose() == null) {
      return Result.reject(RejectReason.NULL_DATA);
    }

    double x = data.pose().getMeasureX().in(Meters);
    double y = data.pose().getMeasureY().in(Meters);
    double heading = data.pose().getRotation().getMeasure().in(Radians);
    if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)) {
      return Result.reject(RejectReason.NON_FINITE_POSE);
    }

    if (data.timestamp() == null) {
      return Result.reject(RejectReason.NON_FINITE_TIMESTAMP);
    }
    Time timestamp = data.timestamp();
    if (!Double.isFinite(timestamp.in(Seconds))) {
      return Result.reject(RejectReason.NON_FINITE_TIMESTAMP);
    }
    if (now != null) {
      if (timestamp.minus(now).gt(VisionConstants.MAX_FUTURE_SKEW)) {
        return Result.reject(RejectReason.FUTURE_TIMESTAMP);
      }
      if (now.minus(timestamp).gt(VisionConstants.MAX_MEASUREMENT_AGE)) {
        return Result.reject(RejectReason.STALE_TIMESTAMP);
      }
    }

    if (data.stdDevs() == null
        || data.stdDevs().x() == null
        || data.stdDevs().y() == null
        || data.stdDevs().heading() == null) {
      return Result.reject(RejectReason.NON_FINITE_STD_DEV);
    }

    double stdX = data.stdDevs().x().in(Meters);
    double stdY = data.stdDevs().y().in(Meters);
    double stdHeading = data.stdDevs().heading().in(Radians);
    if (!Double.isFinite(stdX)
        || !Double.isFinite(stdY)
        || !Double.isFinite(stdHeading)) {
      return Result.reject(RejectReason.NON_FINITE_STD_DEV);
    }
    if (stdX < VisionConstants.MIN_STD_DEV_METERS.in(Meters)
        || stdY < VisionConstants.MIN_STD_DEV_METERS.in(Meters)
        || stdX > VisionConstants.MAX_STD_DEV_METERS.in(Meters)
        || stdY > VisionConstants.MAX_STD_DEV_METERS.in(Meters)
        || stdHeading < VisionConstants.MIN_STD_DEV_HEADING.in(Radians)
        || stdHeading > VisionConstants.MAX_STD_DEV_HEADING.in(Radians)) {
      return Result.reject(RejectReason.BAD_STD_DEV);
    }

    int[] targetIds = data.targetIds();
    if (targetIds == null || targetIds.length == 0) {
      return Result.reject(RejectReason.NO_TAGS);
    }
    for (int tagId : targetIds) {
      if (tagId <= 0 || tagId > VisionConstants.MAX_TAG_ID) {
        return Result.reject(RejectReason.BAD_TAG_ID);
      }
    }

    if (currentPose != null) {
      double currentX = currentPose.getMeasureX().in(Meters);
      double currentY = currentPose.getMeasureY().in(Meters);
      double currentHeading = currentPose.getRotation().getMeasure().in(Radians);
      boolean validCurrent =
          Double.isFinite(currentX)
              && Double.isFinite(currentY)
              && Double.isFinite(currentHeading);
      boolean atOrigin =
          validCurrent
              && Math.abs(currentX) < 1e-6
              && Math.abs(currentY) < 1e-6
              && Math.abs(currentHeading) < 1e-6;
      if (validCurrent && !atOrigin) {
        double jump = Math.hypot(x - currentX, y - currentY);
        if (jump > VisionConstants.MAX_POSE_JUMP.in(Meters)) {
          return Result.reject(RejectReason.POSE_JUMP);
        }
      }
    }

    return Result.accept();
  }
}
