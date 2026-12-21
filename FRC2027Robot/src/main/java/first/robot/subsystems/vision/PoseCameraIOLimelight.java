// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.vision;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Seconds;

import com.limelightvision.FiducialTarget;
import com.limelightvision.Limelight;
import com.limelightvision.PoseEstimate;
import com.limelightvision.PoseEstimateType;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.units.measure.Angle;

/** Limelight MegaTag2 implementation of a pose-estimating camera. */
public class PoseCameraIOLimelight implements PoseCameraIO {
  private final Limelight limelight;
  private final VisionConfig config;
  private final Supplier<Angle> headingSupplier;

  public PoseCameraIOLimelight(VisionConfig config, Supplier<Angle> headingSupplier) {
    this.config = config;
    this.headingSupplier = headingSupplier;

    if (config.offset().equals(new Transform3d())) {
      limelight = new Limelight(config.name());
    } else {
      limelight =
          new Limelight(
              config.name(),
              new Pose3d(
                  config.offset().getTranslation(), config.offset().getRotation()));
    }
  }

  @Override
  public void updateInputs(PoseCameraIOInputs inputs) {
    inputs.name = config.name();
    inputs.offset = config.offset();
    inputs.connected = limelight.isConnected();

    // MegaTag2 needs the robot heading for field-relative yaw.
    limelight.setRobotOrientation(headingSupplier.get().in(Degrees));

    List<VisionData> measurements = new ArrayList<>();
    Set<Integer> seenTags = new HashSet<>();

    PoseEstimate[] estimates =
        limelight.readAcceptedPoseEstimates(PoseEstimateType.MT2_WPIBLUE);
    int first = Math.max(0, estimates.length - VisionConstants.MAX_FRAMES_PER_UPDATE);
    for (int i = first; i < estimates.length; i++) {
      PoseEstimate estimate = estimates[i];
      if (estimate == null || !estimate.isValid() || estimate.pose == null) {
        continue;
      }

      VisionConstants.StdDevs stdDevs = VisionConstants.LIMELIGHT_DEFAULT_STD_DEVS;
      if (estimate.reportedStdDevs != null && estimate.reportedStdDevs.length >= 3) {
        stdDevs =
            new VisionConstants.StdDevs(
                Meters.of(estimate.reportedStdDevs[0]),
                Meters.of(estimate.reportedStdDevs[1]),
                Radians.of(estimate.reportedStdDevs[2]));
      }

      int[] targetIds = targetIds(estimate);
      for (int targetId : targetIds) {
        seenTags.add(targetId);
      }

      measurements.add(
          new VisionData(
              estimate.pose,
              Seconds.of(estimate.timestampSeconds),
              stdDevs,
              targetIds));
    }

    inputs.lastSeenTagIds = seenTags.stream().mapToInt(Integer::intValue).toArray();
    PoseCameraIO.storeMeasurements(inputs, measurements);
  }

  private static int[] targetIds(PoseEstimate estimate) {
    if (estimate.rawFiducials == null) {
      return new int[0];
    }
    List<Integer> ids = new ArrayList<>();
    for (FiducialTarget target : estimate.rawFiducials) {
      if (target != null) {
        ids.add(target.fiducialId);
      }
    }
    return ids.stream().mapToInt(Integer::intValue).toArray();
  }
}
