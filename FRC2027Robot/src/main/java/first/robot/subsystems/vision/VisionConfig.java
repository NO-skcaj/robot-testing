// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.vision;

import org.wpilib.math.geometry.Transform3d;

/** Configuration for one pose-estimating camera. */
public record VisionConfig(String name, CameraType type, Transform3d offset) {
  public enum CameraType {
    PHOTON,
    LIMELIGHT
  }
}
