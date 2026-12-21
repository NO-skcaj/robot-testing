// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.vision;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.units.measure.Time;

/** Hardware abstraction for one pose-estimating camera. */
public interface PoseCameraIO {
  /** One robot pose measurement and its trust values. */
  record VisionData(
      Pose2d pose, Time timestamp, VisionConstants.StdDevs stdDevs, int[] targetIds) {}

  default void updateInputs(PoseCameraIOInputs inputs) {}

  /** Copies runtime measurements into the logged inputs. */
  static void storeMeasurements(
      PoseCameraIOInputs inputs, List<VisionData> measurements) {
    int count = measurements.size();
    inputs.measurementPoses = new Pose2d[count];
    inputs.measurementTimestampsSeconds = new double[count];
    inputs.measurementStdDevXMeters = new double[count];
    inputs.measurementStdDevYMeters = new double[count];
    inputs.measurementStdDevHeadingRadians = new double[count];
    inputs.measurementTargetIds = new int[count][];

    for (int i = 0; i < count; i++) {
      VisionData data = measurements.get(i);
      inputs.measurementPoses[i] = data.pose();
      inputs.measurementTimestampsSeconds[i] = data.timestamp().in(Seconds);
      inputs.measurementStdDevXMeters[i] = data.stdDevs().x().in(Meters);
      inputs.measurementStdDevYMeters[i] = data.stdDevs().y().in(Meters);
      inputs.measurementStdDevHeadingRadians[i] =
          data.stdDevs().heading().in(Radians);
      inputs.measurementTargetIds[i] = data.targetIds();
    }
  }

  /** Rebuilds runtime measurements from the logged inputs. */
  static List<VisionData> loadMeasurements(PoseCameraIOInputs inputs) {
    int count = inputs.measurementPoses.length;
    count = Math.min(count, inputs.measurementTimestampsSeconds.length);
    count = Math.min(count, inputs.measurementStdDevXMeters.length);
    count = Math.min(count, inputs.measurementStdDevYMeters.length);
    count = Math.min(count, inputs.measurementStdDevHeadingRadians.length);
    count = Math.min(count, inputs.measurementTargetIds.length);

    List<VisionData> measurements = new ArrayList<>(count);
    for (int i = 0; i < count; i++) {
      VisionConstants.StdDevs stdDevs =
          new VisionConstants.StdDevs(
              Meters.of(inputs.measurementStdDevXMeters[i]),
              Meters.of(inputs.measurementStdDevYMeters[i]),
              Radians.of(inputs.measurementStdDevHeadingRadians[i]));
      measurements.add(
          new VisionData(
              inputs.measurementPoses[i],
              Seconds.of(inputs.measurementTimestampsSeconds[i]),
              stdDevs,
              inputs.measurementTargetIds[i]));
    }
    return measurements;
  }
}
