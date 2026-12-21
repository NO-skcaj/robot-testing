// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.vision;

import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

/** PhotonVision implementation of a pose-estimating camera. */
public class PoseCameraIOPhoton implements PoseCameraIO {
  protected final PhotonCamera camera;
  private final PhotonPoseEstimator estimator;
  private final VisionConfig config;

  public PoseCameraIOPhoton(VisionConfig config) {
    this.config = config;
    camera = new PhotonCamera(config.name());
    estimator = new PhotonPoseEstimator(VisionConstants.FIELD, config.offset());
  }

  @Override
  public void updateInputs(PoseCameraIOInputs inputs) {
    inputs.name = config.name();
    inputs.offset = config.offset();
    inputs.connected = camera.isConnected();

    List<VisionData> measurements = new ArrayList<>();
    Set<Integer> seenTags = new HashSet<>();

    List<PhotonPipelineResult> allResults = camera.getAllUnreadResults();
    int first = Math.max(0, allResults.size() - VisionConstants.MAX_FRAMES_PER_UPDATE);
    for (int i = first; i < allResults.size(); i++) {
      PhotonPipelineResult result = allResults.get(i);
      if (!result.hasTargets()) {
        continue;
      }

      // Try multi-tag first. Ambiguity of a single tag does not apply to a multi-tag estimate.
      Optional<EstimatedRobotPose> estimate = estimator.estimateCoprocMultiTagPose(result);
      boolean multiTag = estimate.isPresent();
      if (estimate.isEmpty()) {
        PhotonTrackedTarget bestTarget = result.getBestTarget();
        if (bestTarget == null || bestTarget.poseAmbiguity > 0.3) {
          continue;
        }
        estimate = estimator.estimateLowestAmbiguityPose(result);
      }
      if (estimate.isEmpty()) {
        continue;
      }

      EstimatedRobotPose robotPose = estimate.get();
      int[] targetIds =
          robotPose.targetsUsed.stream()
              .mapToInt(PhotonTrackedTarget::getFiducialId)
              .toArray();
      for (int targetId : targetIds) {
        seenTags.add(targetId);
      }

      VisionConstants.StdDevs stdDevs =
          multiTag
              ? VisionConstants.PHOTON_MULTI_TAG_STD_DEVS
              : VisionConstants.PHOTON_SINGLE_TAG_STD_DEVS;
      measurements.add(
          new VisionData(
              robotPose.estimatedPose.toPose2d(),
              Seconds.of(robotPose.timestampSeconds),
              stdDevs,
              targetIds));
    }

    inputs.lastSeenTagIds = seenTags.stream().mapToInt(Integer::intValue).toArray();
    PoseCameraIO.storeMeasurements(inputs, measurements);
  }
}
