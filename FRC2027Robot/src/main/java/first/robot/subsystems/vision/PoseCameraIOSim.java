// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.vision;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Hertz;
import static org.wpilib.units.Units.Milliseconds;

import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Frequency;
import org.wpilib.units.measure.Time;

/** PhotonVision simulation implementation of a pose-estimating camera. */
public class PoseCameraIOSim extends PoseCameraIOPhoton {
  private static final int X_RESOLUTION = 1200;
  private static final int Y_RESOLUTION = 800;
  private static final Angle FOV = Degrees.of(70.0);
  private static final Frequency FPS = Hertz.of(15.0);
  private static final Time AVG_LATENCY = Milliseconds.of(50.0);
  private static final Time LATENCY_STD_DEV = Milliseconds.of(15.0);

  private static final VisionSystemSim VISION_SIM = new VisionSystemSim("main");

  static {
    VISION_SIM.addAprilTags(VisionConstants.FIELD);
  }

  private final PhotonCameraSim simCamera;

  public PoseCameraIOSim(VisionConfig config) {
    super(config);

    SimCameraProperties cameraProperties = new SimCameraProperties();
    cameraProperties.setCalibration(X_RESOLUTION, Y_RESOLUTION, new Rotation2d(FOV));
    cameraProperties.setCalibError(0.35, 0.10);
    cameraProperties.setFPS(FPS.in(Hertz));
    cameraProperties.setAvgLatencyMs(AVG_LATENCY.in(Milliseconds));
    cameraProperties.setLatencyStdDevMs(LATENCY_STD_DEV.in(Milliseconds));

    simCamera =
        new PhotonCameraSim(camera, cameraProperties, VisionConstants.FIELD);
    simCamera.enableDrawWireframe(false);
    VISION_SIM.addCamera(simCamera, config.offset());
  }

  /** Updates the simulated robot pose for all simulated cameras. */
  public static void updateRobotPose(Pose2d robotPose) {
    VISION_SIM.update(robotPose);
  }
}
